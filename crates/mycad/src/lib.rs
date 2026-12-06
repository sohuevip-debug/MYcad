#[cfg(target_os = "windows")]
#[link(name = "Advapi32")]
unsafe extern "system" {}

use std::{
    collections::HashSet,
    fs::File,
    path::Path,
};

use cadrum::{Color, DVec3, Edge, Face, Mesh, Solid, Surface, SurfaceKind};
use glam::DVec2;
use glam::{Affine3A, Quat, Vec3};
use memmap2::Mmap;
use mycad_import_types::ImportedModel;
use rvm_rs::{
    Store, Visitor, parse_rvm, traverse,
    export::tessellator::{Tessellate, get_scale},
    math::BBox3,
    store::{Attribute, Geometry, GeometryKind, GeometryId, GeometryType, Node, NodeId, NodeKind},
};


/// Convert RVM analytic primitives and validated planar FacetGroup shells to OCCT B-Rep.
/// Open, non-manifold or non-planar FacetGroups remain mesh-only; a triangle mesh
/// is never promoted to an exact solid without independent topology validation.
/// Normalize RVM's f32 full-turn value before passing it to OCCT.
/// Casting f32::consts::TAU to f64 yields a value slightly above f64::consts::TAU.
fn normalize_rvm_sweep_angle(angle: f64) -> Option<f64> {
    const ANGLE_TOLERANCE: f64 = 1.0e-6;
    let full_turn = std::f64::consts::TAU;
    if !angle.is_finite() || angle <= 0.0 || angle > full_turn + ANGLE_TOLERANCE {
        return None;
    }
    if (angle - full_turn).abs() <= ANGLE_TOLERANCE {
        Some(full_turn)
    } else {
        Some(angle)
    }
}

fn facet_point_key(point: DVec3, origin: DVec3, tolerance: f64) -> (i64, i64, i64) {
    let relative = (point - origin) / tolerance;
    (relative.x.round() as i64, relative.y.round() as i64, relative.z.round() as i64)
}

fn cross2(a: DVec2, b: DVec2, c: DVec2) -> f64 {
    (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
}

fn point_on_segment2(point: DVec2, a: DVec2, b: DVec2, eps: f64) -> bool {
    cross2(a, b, point).abs() <= eps
        && point.x >= a.x.min(b.x) - eps
        && point.x <= a.x.max(b.x) + eps
        && point.y >= a.y.min(b.y) - eps
        && point.y <= a.y.max(b.y) + eps
}

fn segments_intersect2(a: DVec2, b: DVec2, c: DVec2, d: DVec2, eps: f64) -> bool {
    let ab_c = cross2(a, b, c);
    let ab_d = cross2(a, b, d);
    let cd_a = cross2(c, d, a);
    let cd_b = cross2(c, d, b);
    if ((ab_c > eps && ab_d < -eps) || (ab_c < -eps && ab_d > eps))
        && ((cd_a > eps && cd_b < -eps) || (cd_a < -eps && cd_b > eps)) {
        return true;
    }
    (ab_c.abs() <= eps && point_on_segment2(c, a, b, eps))
        || (ab_d.abs() <= eps && point_on_segment2(d, a, b, eps))
        || (cd_a.abs() <= eps && point_on_segment2(a, c, d, eps))
        || (cd_b.abs() <= eps && point_on_segment2(b, c, d, eps))
}

fn contour_self_intersects(points: &[DVec2], eps: f64) -> bool {
    let n = points.len();
    for i in 0..n {
        let i_next = (i + 1) % n;
        for j in (i + 1)..n {
            let j_next = (j + 1) % n;
            // Consecutive edges share an intended vertex; the first and last
            // edges are consecutive as well.
            if i == j || i_next == j || j_next == i {
                continue;
            }
            if segments_intersect2(points[i], points[i_next], points[j], points[j_next], eps) {
                return true;
            }
        }
    }
    false
}

fn contours_intersect(a: &[DVec2], b: &[DVec2], eps: f64) -> bool {
    for i in 0..a.len() {
        for j in 0..b.len() {
            if segments_intersect2(a[i], a[(i + 1) % a.len()], b[j], b[(j + 1) % b.len()], eps) {
                return true;
            }
        }
    }
    false
}

fn point_in_polygon2(point: DVec2, polygon: &[DVec2]) -> bool {
    let mut inside = false;
    for i in 0..polygon.len() {
        let a = polygon[i];
        let b = polygon[(i + 1) % polygon.len()];
        if (a.y > point.y) != (b.y > point.y) {
            let x_at_y = a.x + (point.y - a.y) * (b.x - a.x) / (b.y - a.y);
            if point.x < x_at_y {
                inside = !inside;
            }
        }
    }
    inside
}

fn signed_area2(polygon: &[DVec2]) -> f64 {
    let mut twice_area = 0.0;
    for i in 0..polygon.len() {
        let a = polygon[i];
        let b = polygon[(i + 1) % polygon.len()];
        twice_area += a.x * b.y - b.x * a.y;
    }
    twice_area * 0.5
}

/// Convert an RVM FacetGroup only when its polygon boundaries describe one
/// consistently oriented, closed, planar two-manifold shell. Open sheets,
/// T-junctions, non-planar polygons and non-manifold edges remain mesh-only.
fn build_facet_group_solid(group: &rvm_rs::store::geometry::FacetGroup) -> Result<Solid, String> {
    if group.polygons.is_empty() {
        return Err("RVM FacetGroup 不包含多边形面".into());
    }

    let mut all_points = Vec::new();
    let mut contours_by_polygon: Vec<Vec<Vec<DVec3>>> = Vec::with_capacity(group.polygons.len());
    for (polygon_index, polygon) in group.polygons.iter().enumerate() {
        if polygon.contours.is_empty() {
            return Err(format!("RVM FacetGroup 第 {} 个多边形没有轮廓", polygon_index + 1));
        }
        let mut contours = Vec::with_capacity(polygon.contours.len());
        for (contour_index, contour) in polygon.contours.iter().enumerate() {
            let mut points: Vec<DVec3> = contour.vertices.iter()
                .map(|p| DVec3::new(p.x as f64, p.y as f64, p.z as f64))
                .collect();
            if points.iter().any(|p| !p.is_finite()) {
                return Err(format!("RVM FacetGroup 第 {} 个多边形第 {} 个轮廓含非有限坐标", polygon_index + 1, contour_index + 1));
            }
            if points.len() >= 2 && points[0].distance(*points.last().unwrap()) <= 1.0e-7 {
                points.pop();
            }
            if points.len() < 3 {
                return Err(format!("RVM FacetGroup 第 {} 个多边形第 {} 个轮廓少于三个有效顶点", polygon_index + 1, contour_index + 1));
            }
            all_points.extend(points.iter().copied());
            contours.push(points);
        }
        contours_by_polygon.push(contours);
    }

    let mut minimum = DVec3::splat(f64::INFINITY);
    let mut maximum = DVec3::splat(f64::NEG_INFINITY);
    for point in &all_points {
        minimum = minimum.min(*point);
        maximum = maximum.max(*point);
    }
    let diagonal = (maximum - minimum).length();
    if !diagonal.is_finite() || diagonal <= 1.0e-9 {
        return Err("RVM FacetGroup 尺寸退化".into());
    }
    // RVM coordinates are stored as f32. This tolerance accommodates their
    // representational precision while remaining scale-relative.
    let tolerance = (diagonal * 1.0e-7).max(1.0e-6);

    type VertexKey = (i64, i64, i64);
    type EdgeKey = (VertexKey, VertexKey);
    let mut edge_uses: std::collections::HashMap<EdgeKey, (usize, i32)> = std::collections::HashMap::new();
    // The link of every vertex in a closed 2-manifold must be one connected
    // cycle. Edge incidence alone misses two shells that touch at one vertex.
    let mut vertex_links: std::collections::HashMap<
        VertexKey,
        std::collections::HashMap<VertexKey, HashSet<VertexKey>>,
    > = std::collections::HashMap::new();
    let mut faces = Vec::with_capacity(contours_by_polygon.len());

    for (polygon_index, contours) in contours_by_polygon.iter().enumerate() {
        let outer = &contours[0];
        let origin = outer[0];
        let mut area_normal = DVec3::ZERO;
        for i in 0..outer.len() {
            area_normal += (outer[i] - origin).cross(outer[(i + 1) % outer.len()] - origin);
        }
        if !area_normal.is_finite() || area_normal.length() <= tolerance * tolerance {
            return Err(format!("RVM FacetGroup 第 {} 个多边形面积退化", polygon_index + 1));
        }
        let normal = area_normal.normalize();
        for contour in contours {
            for point in contour {
                if (point - origin).dot(normal).abs() > tolerance {
                    return Err(format!("RVM FacetGroup 第 {} 个多边形不是平面轮廓，拒绝近似成平面 B-Rep", polygon_index + 1));
                }
            }
        }

        let mut axis_x = (outer[1] - outer[0]) - normal * (outer[1] - outer[0]).dot(normal);
        if axis_x.length() <= tolerance {
            return Err(format!("RVM FacetGroup 第 {} 个多边形无法建立平面局部坐标系", polygon_index + 1));
        }
        axis_x = axis_x.normalize();
        let axis_y = normal.cross(axis_x).normalize();
        let projected: Vec<Vec<DVec2>> = contours.iter().map(|contour| {
            contour.iter().map(|point| {
                let delta = *point - origin;
                DVec2::new(delta.dot(axis_x), delta.dot(axis_y))
            }).collect()
        }).collect();
        let area_tolerance = tolerance * tolerance;
        for (contour_index, contour) in projected.iter().enumerate() {
            if contour_self_intersects(contour, area_tolerance) {
                return Err(format!(
                    "RVM FacetGroup 第 {} 个多边形第 {} 个轮廓存在自交或自接触，拒绝构造 B-Rep",
                    polygon_index + 1, contour_index + 1
                ));
            }
            if contour_index > 0 && !point_in_polygon2(contour[0], &projected[0]) {
                return Err(format!(
                    "RVM FacetGroup 第 {} 个多边形的内轮廓 {} 不在外轮廓内部，拒绝构造 B-Rep",
                    polygon_index + 1, contour_index + 1
                ));
            }
            if contour_index > 0 && signed_area2(contour) >= -area_tolerance {
                return Err(format!(
                    "RVM FacetGroup 第 {} 个多边形的孔洞轮廓 {} 方向错误：相对于外轮廓法向必须为顺时针，拒绝构造 B-Rep",
                    polygon_index + 1, contour_index + 1
                ));
            }
            for other_index in 0..contour_index {
                if contours_intersect(contour, &projected[other_index], area_tolerance) {
                    return Err(format!(
                        "RVM FacetGroup 第 {} 个多边形的轮廓 {} 与轮廓 {} 相交或接触，拒绝构造 B-Rep",
                        polygon_index + 1, other_index + 1, contour_index + 1
                    ));
                }
                // The first contour is the outer boundary; subsequent
                // contours are holes. Holes may not contain or nest inside
                // one another because that would describe an island region.
                if other_index > 0
                    && (point_in_polygon2(contour[0], &projected[other_index])
                        || point_in_polygon2(projected[other_index][0], contour)) {
                    return Err(format!(
                        "RVM FacetGroup 第 {} 个多边形存在相互嵌套的内轮廓，当前不支持岛状区域，拒绝构造 B-Rep",
                        polygon_index + 1
                    ));
                }
            }
        }
        let surface = Surface {
            origin,
            axis_z: normal,
            axis_x,
            kind: SurfaceKind::Plane,
        };

        let mut face_edges = Vec::new();
        for contour in contours {
            for i in 0..contour.len() {
                let a = contour[i];
                let b = contour[(i + 1) % contour.len()];
                if a.distance(b) <= tolerance {
                    return Err(format!("RVM FacetGroup 第 {} 个多边形存在零长度边", polygon_index + 1));
                }
                let ka = facet_point_key(a, minimum, tolerance);
                let kb = facet_point_key(b, minimum, tolerance);
                if ka == kb {
                    return Err(format!("RVM FacetGroup 第 {} 个多边形边长小于拓扑容差", polygon_index + 1));
                }
                let (key, direction) = if ka < kb { ((ka, kb), 1) } else { ((kb, ka), -1) };
                let entry = edge_uses.entry(key).or_insert((0, 0));
                entry.0 += 1;
                entry.1 += direction;

                let previous = facet_point_key(contour[(i + contour.len() - 1) % contour.len()], minimum, tolerance);
                let next = facet_point_key(contour[(i + 1) % contour.len()], minimum, tolerance);
                if previous == next || previous == ka || next == ka {
                    return Err(format!("RVM FacetGroup 第 {} 个多边形存在退化顶点扇区", polygon_index + 1));
                }
                vertex_links.entry(ka).or_default()
                    .entry(previous).or_default().insert(next);
                vertex_links.entry(ka).or_default()
                    .entry(next).or_default().insert(previous);
            }
            let loop_edges = Edge::polygon(contour.iter())
                .map_err(|error| format!("RVM FacetGroup 第 {} 个多边形轮廓构造失败：{error}", polygon_index + 1))?;
            face_edges.extend(loop_edges);
        }
        let face = Face::face(&surface, face_edges.iter())
            .map_err(|error| format!("RVM FacetGroup 第 {} 个平面面构造失败：{error}", polygon_index + 1))?;
        faces.push(face);
    }

    for (edge, (count, direction)) in edge_uses {
        if count != 2 || direction != 0 {
            return Err(format!(
                "RVM FacetGroup 不是闭合且定向一致的二流形：边 {:?} 出现 {} 次，方向和为 {}（要求恰好两次且方向相反）",
                edge, count, direction
            ));
        }
    }

    for (vertex, link) in &vertex_links {
        if link.values().any(|adjacent| adjacent.len() != 2) {
            return Err(format!(
                "RVM FacetGroup 顶点 {:?} 的邻接环存在度数不是 2 的节点，不是二流形顶点",
                vertex
            ));
        }
        let Some(start) = link.keys().next().copied() else { continue };
        let mut visited = HashSet::new();
        let mut stack = vec![start];
        while let Some(current) = stack.pop() {
            if !visited.insert(current) { continue; }
            if let Some(adjacent) = link.get(&current) {
                stack.extend(adjacent.iter().filter(|neighbor| !visited.contains(neighbor)).copied());
            }
        }
        if visited.len() != link.len() {
            return Err(format!(
                "RVM FacetGroup 顶点 {:?} 的邻接环分裂为多个分量，存在顶点接触或非流形拓扑",
                vertex
            ));
        }
    }

    let solid = Solid::sew(faces.iter(), tolerance * 2.0)
        .map_err(|error| format!("RVM FacetGroup OCCT Sewing 未形成单一闭合实体：{error}"))?;
    let volume = solid.volume();
    if !volume.is_finite() || volume <= tolerance.powi(3) {
        return Err(format!("RVM FacetGroup Sewing 后实体体积无效：{volume}"));
    }
    Ok(solid)
}

fn build_native_brep(geometry: &Geometry) -> Result<Option<Vec<u8>>, String> {
    let (mut solid, base_volume) = match &geometry.kind {
        GeometryKind::Box(value) => {
            let [x, y, z] = value.lengths;
            if ![x, y, z].iter().all(|v| v.is_finite() && *v > 0.0) {
                return Err("RVM Box 尺寸无效，不能构造 B-Rep".into());
            }
            (Solid::cube(
                DVec3::new(-(x as f64) * 0.5, -(y as f64) * 0.5, -(z as f64) * 0.5),
                DVec3::new((x as f64) * 0.5, (y as f64) * 0.5, (z as f64) * 0.5),
            ), (x as f64) * (y as f64) * (z as f64))
        }
        GeometryKind::Cylinder(value) => {
            if !value.radius.is_finite() || value.radius <= 0.0
                || !value.height.is_finite() || value.height <= 0.0 {
                return Err("RVM Cylinder 半径或高度无效，不能构造 B-Rep".into());
            }
            (Solid::cylinder(value.radius as f64, DVec3::Z * value.height as f64)
                .translate(DVec3::Z * (-(value.height as f64) * 0.5)),
             std::f64::consts::PI * (value.radius as f64).powi(2) * value.height as f64)
        }
        GeometryKind::Sphere(value) => {
            if !value.radius.is_finite() || value.radius <= 0.0 {
                return Err("RVM Sphere 半径无效，不能构造 B-Rep".into());
            }
            (Solid::sphere(value.radius as f64),
             (4.0 / 3.0) * std::f64::consts::PI * (value.radius as f64).powi(3))
        }
        GeometryKind::Pyramid(value) => {
            let [bx, by] = value.bottom;
            let [tx, ty] = value.top;
            let [ox, oy] = value.offset;
            let h = value.height;
            if ![bx, by, tx, ty, ox, oy, h].iter().all(|v| v.is_finite())
                || bx <= 0.0 || by <= 0.0 || tx <= 0.0 || ty <= 0.0 || h <= 0.0 {
                return Err("RVM Pyramid 截面尺寸或高度无效，不能构造 B-Rep".into());
            }
            // rvm-rs converts the builder's Y axis into the RVM Z axis:
            // both rectangular sections therefore lie in XY, at +/- height/2.
            let bottom_points = [
                DVec3::new(-(bx as f64) * 0.5, -(by as f64) * 0.5, -(h as f64) * 0.5),
                DVec3::new((bx as f64) * 0.5, -(by as f64) * 0.5, -(h as f64) * 0.5),
                DVec3::new((bx as f64) * 0.5, (by as f64) * 0.5, -(h as f64) * 0.5),
                DVec3::new(-(bx as f64) * 0.5, (by as f64) * 0.5, -(h as f64) * 0.5),
            ];
            let top_points = [
                DVec3::new(ox as f64 - (tx as f64) * 0.5, oy as f64 - (ty as f64) * 0.5, (h as f64) * 0.5),
                DVec3::new(ox as f64 + (tx as f64) * 0.5, oy as f64 - (ty as f64) * 0.5, (h as f64) * 0.5),
                DVec3::new(ox as f64 + (tx as f64) * 0.5, oy as f64 + (ty as f64) * 0.5, (h as f64) * 0.5),
                DVec3::new(ox as f64 - (tx as f64) * 0.5, oy as f64 + (ty as f64) * 0.5, (h as f64) * 0.5),
            ];
            let bottom = Edge::polygon(&bottom_points)
                .map_err(|error| format!("RVM Pyramid 底截面构造失败：{error}"))?;
            let top = Edge::polygon(&top_points)
                .map_err(|error| format!("RVM Pyramid 顶截面构造失败：{error}"))?;
            let solid = Solid::loft(&[bottom, top], true)
                .map_err(|error| format!("RVM Pyramid OCCT 放样失败：{error}"))?;
            let a0 = (bx as f64) * (by as f64);
            let a1 = (tx as f64) * (ty as f64);
            (solid, (h as f64) / 6.0 * (2.0 * a0 + (bx as f64) * (ty as f64) + (tx as f64) * (by as f64) + 2.0 * a1))
        }
        GeometryKind::Snout(value) => {
            let values = [
                value.radius_bottom, value.radius_top, value.height,
                value.offset_x, value.offset_y,
                value.bottom_shear_x, value.bottom_shear_y,
                value.top_shear_x, value.top_shear_y,
            ];
            if !values.iter().all(|v| v.is_finite())
                || value.radius_bottom <= 0.0 || value.radius_top <= 0.0 || value.height <= 0.0 {
                return Err("RVM Snout 半径、高度或偏移参数无效，不能构造 B-Rep".into());
            }
            // Only parallel end planes are supported by this circular-section loft.
            // A sheared cap needs a phase-locked oblique section and is kept mesh-only.
            let shear_eps = 1.0e-6;
            if value.bottom_shear_x.abs() > shear_eps || value.bottom_shear_y.abs() > shear_eps
                || value.top_shear_x.abs() > shear_eps || value.top_shear_y.abs() > shear_eps {
                return Err("RVM Snout 含端面剪切角；当前放样路径尚不能保证截面相位与剪切平面精确对应，保留网格".into());
            }
            let bottom = [Edge::circle(value.radius_bottom as f64, DVec3::Z)
                .map_err(|error| format!("RVM Snout 底圆构造失败：{error}"))?
                .translate(DVec3::new(
                    -(value.offset_x as f64) * 0.5,
                    -(value.offset_y as f64) * 0.5,
                    -(value.height as f64) * 0.5,
                ))];
            let top = [Edge::circle(value.radius_top as f64, DVec3::Z)
                .map_err(|error| format!("RVM Snout 顶圆构造失败：{error}"))?
                .translate(DVec3::new(
                    (value.offset_x as f64) * 0.5,
                    (value.offset_y as f64) * 0.5,
                    (value.height as f64) * 0.5,
                ))];
            let solid = Solid::loft(&[bottom, top], true)
                .map_err(|error| format!("RVM Snout OCCT 放样失败：{error}"))?;
            let rb = value.radius_bottom as f64;
            let rt = value.radius_top as f64;
            let h = value.height as f64;
            (solid, std::f64::consts::PI * h / 3.0 * (rb * rb + rb * rt + rt * rt))
        }
        GeometryKind::CircularTorus(value) => {
            let major = value.offset as f64;
            let minor = value.radius as f64;
            let angle = normalize_rvm_sweep_angle(value.angle as f64)
                .ok_or_else(|| "RVM CircularTorus 半径关系或扫掠角无效/自交，不能构造精确 B-Rep".to_string())?;
            if ![major, minor].iter().all(|v| v.is_finite()) || major <= minor || minor <= 0.0 {
                return Err("RVM CircularTorus 半径关系或扫掠角无效/自交，不能构造精确 B-Rep".into());
            }
            let profile = [Edge::circle(minor, DVec3::Y)
                .map_err(|error| format!("RVM CircularTorus 截面构造失败：{error}"))?
                .translate(DVec3::X * major)];
            let solid = Solid::revolve(&profile, DVec3::ZERO, DVec3::Z, angle)
                .map_err(|error| format!("RVM CircularTorus OCCT 旋转失败：{error}"))?;
            (solid, std::f64::consts::PI * minor * minor * major * angle)
        }
        GeometryKind::RectangularTorus(value) => {
            let inner = value.inner_radius as f64;
            let outer = value.outer_radius as f64;
            let height = value.height as f64;
            let angle = normalize_rvm_sweep_angle(value.angle as f64)
                .ok_or_else(|| "RVM RectangularTorus 截面尺寸或扫掠角无效，不能构造 B-Rep".to_string())?;
            if ![inner, outer, height].iter().all(|v| v.is_finite())
                || inner <= 0.0 || outer <= inner || height <= 0.0 {
                return Err("RVM RectangularTorus 截面尺寸或扫掠角无效，不能构造 B-Rep".into());
            }
            let points = [
                DVec3::new(inner, 0.0, -height * 0.5),
                DVec3::new(outer, 0.0, -height * 0.5),
                DVec3::new(outer, 0.0, height * 0.5),
                DVec3::new(inner, 0.0, height * 0.5),
            ];
            let profile = Edge::polygon(&points)
                .map_err(|error| format!("RVM RectangularTorus 截面构造失败：{error}"))?;
            let solid = Solid::revolve(&profile, DVec3::ZERO, DVec3::Z, angle)
                .map_err(|error| format!("RVM RectangularTorus OCCT 旋转失败：{error}"))?;
            (solid, (outer * outer - inner * inner) * height * angle * 0.5)
        }
        GeometryKind::SphericalDish(value) => {
            let base = value.base_radius as f64;
            let height = value.height as f64;
            if !base.is_finite() || !height.is_finite() || base <= 0.0 || height <= 0.0 {
                return Err("RVM SphericalDish 底半径或高度无效，不能构造 B-Rep".into());
            }
            let radius = (base * base + height * height) / (2.0 * height);
            let ratio = (base / radius).clamp(-1.0, 1.0);
            let mut arc = ratio.asin();
            if base < height { arc = std::f64::consts::PI - arc; }
            let start = DVec3::new(0.0, 0.0, height);
            let mid_angle = arc * 0.5;
            let mid = DVec3::new(
                radius * mid_angle.sin(), 0.0,
                height - radius + radius * mid_angle.cos(),
            );
            let end = DVec3::new(base, 0.0, 0.0);
            let arc_edge = Edge::arc_3pts(start, mid, end)
                .map_err(|error| format!("RVM SphericalDish 球面弧构造失败：{error}"))?;
            // Close the spherical cap against the rotation axis, not with
            // a diagonal chord from the rim to the pole (that would subtract a cone).
            let base_edge = Edge::line(end, DVec3::ZERO)
                .map_err(|error| format!("RVM SphericalDish 底边构造失败：{error}"))?;
            let axis_edge = Edge::line(DVec3::ZERO, start)
                .map_err(|error| format!("RVM SphericalDish 轴边构造失败：{error}"))?;
            let profile = [arc_edge, base_edge, axis_edge];
            let solid = Solid::revolve(&profile, DVec3::ZERO, DVec3::Z, std::f64::consts::TAU)
                .map_err(|error| format!("RVM SphericalDish OCCT 旋转失败：{error}"))?;
            (solid, std::f64::consts::PI * height * (3.0 * base * base + height * height) / 6.0)
        }
        GeometryKind::EllipticalDish(value) => {
            let base = value.base_radius as f64;
            let height = value.height as f64;
            if !base.is_finite() || !height.is_finite() || base <= 0.0 || height <= 0.0 {
                return Err("RVM EllipticalDish 底半径或高度无效，不能构造 B-Rep".into());
            }
            // RVM defines the meridian as x=a*sin(theta), z=h*cos(theta).
            // Choose the ellipse major axis by the larger semi-axis so the
            // OCCT curve remains an exact trimmed ellipse, never a spline fit.
            let (normal, major_axis, major, minor, start, end) = if base >= height {
                (-DVec3::Y, DVec3::X, base, height,
                    std::f64::consts::FRAC_PI_2, 0.0)
            } else {
                (DVec3::Y, DVec3::Z, height, base,
                    0.0, std::f64::consts::FRAC_PI_2)
            };
            let arc_edge = Edge::ellipse_arc(
                DVec3::ZERO, normal, major_axis, major, minor, start, end,
            ).map_err(|error| format!("RVM EllipticalDish 精确椭圆弧构造失败：{error}"))?;
            let pole = DVec3::new(0.0, 0.0, height);
            let rim = DVec3::new(base, 0.0, 0.0);
            // The cap is bounded by its rim and the rotation axis. A direct
            // rim-to-pole chord would create an ellipsoid cap minus a cone.
            let base_edge = Edge::line(rim, DVec3::ZERO)
                .map_err(|error| format!("RVM EllipticalDish 底边构造失败：{error}"))?;
            let axis_edge = Edge::line(DVec3::ZERO, pole)
                .map_err(|error| format!("RVM EllipticalDish 轴边构造失败：{error}"))?;
            let profile = [arc_edge, base_edge, axis_edge];
            let solid = Solid::revolve(&profile, DVec3::ZERO, DVec3::Z, std::f64::consts::TAU)
                .map_err(|error| format!("RVM EllipticalDish OCCT 旋转失败：{error}"))?;
            (solid, 2.0 * std::f64::consts::PI * base * base * height / 3.0)
        }
        GeometryKind::FacetGroup(value) => {
            let solid = build_facet_group_solid(value)?;
            let volume = solid.volume();
            (solid, volume)
        }
        GeometryKind::Line(_) => {
            return Err("RVM Line 是线性/杆件几何，不作为封闭实体参与精确焊缝识别".into());
        }
    };

    let transform = geometry.transform;
    let matrix = transform.matrix3;
    let x = matrix.x_axis;
    let y = matrix.y_axis;
    let z = matrix.z_axis;
    let sx = x.length();
    let sy = y.length();
    let sz = z.length();
    let max_scale = sx.max(sy).max(sz);
    if !max_scale.is_finite() || max_scale <= 1.0e-8 {
        return Err("RVM PRIM 变换存在零尺度或非有限尺度，不能生成精确 B-Rep".into());
    }
    let tolerance = max_scale * 1.0e-5;
    if (sx - sy).abs() > tolerance || (sx - sz).abs() > tolerance
        || x.dot(y).abs() > sx * sy * 1.0e-5
        || x.dot(z).abs() > sx * sz * 1.0e-5
        || y.dot(z).abs() > sy * sz * 1.0e-5 {
        return Err("RVM PRIM 变换包含非均匀缩放或剪切；当前 OCCT 变换路径不支持，拒绝近似成精确 B-Rep".into());
    }
    if matrix.determinant() <= 0.0 {
        return Err("RVM PRIM 变换包含镜像/反射；当前未实现保拓扑方向的精确反射，拒绝生成 B-Rep".into());
    }

    let (scale, rotation, translation) = transform.to_scale_rotation_translation();
    if !scale.is_finite() || scale.min_element() <= 0.0
        || (scale.x - scale.y).abs() > tolerance
        || (scale.x - scale.z).abs() > tolerance {
        return Err("RVM PRIM 变换分解结果不是正向均匀缩放，拒绝生成 B-Rep".into());
    }
    solid = solid.scale(DVec3::ZERO, scale.x as f64);
    let (axis, angle) = rotation.to_axis_angle();
    if angle.abs() > 1.0e-7 {
        solid = solid.rotate(
            DVec3::ZERO,
            DVec3::new(axis.x as f64, axis.y as f64, axis.z as f64),
            angle as f64,
        );
    }
    solid = solid.translate(DVec3::new(
        translation.x as f64,
        translation.y as f64,
        translation.z as f64,
    ));

    if !solid.is_valid() {
        return Err("OCCT 原生 B-Rep 构造后未通过 BRepCheck_Analyzer 有效性检查".into());
    }

    let color = geometry.color_rgb;
    solid = solid.color(Color {
        r: ((color >> 16) & 0xff) as f32 / 255.0,
        g: ((color >> 8) & 0xff) as f32 / 255.0,
        b: (color & 0xff) as f32 / 255.0,
    });
    let volume = solid.volume();
    let expected_volume = base_volume * (scale.x as f64).powi(3);
    let volume_tolerance = expected_volume.abs().max(1.0) * 1.0e-6;
    if !volume.is_finite() || volume <= 0.0
        || !expected_volume.is_finite()
        || (volume - expected_volume).abs() > volume_tolerance {
        return Err(format!(
            "OCCT 原生实体体积校验失败：实际 {:.9} mm³，参数期望 {:.9} mm³",
            volume, expected_volume
        ));
    }
    let mut bytes = Vec::new();
    Solid::write_brep(std::iter::once(&solid), &mut bytes)
        .map_err(|error| format!("OCCT B-Rep 序列化失败：{error}"))?;
    if bytes.is_empty() {
        return Err("OCCT B-Rep 序列化结果为空".into());
    }
    let restored = Solid::read_brep(&mut std::io::Cursor::new(bytes.as_slice()))
        .map_err(|error| format!("OCCT B-Rep 回读校验失败：{error:?}"))?;
    if restored.len() != 1 {
        return Err(format!("OCCT B-Rep 回读实体数量异常：{}", restored.len()));
    }
    if !restored[0].is_valid() {
        return Err("OCCT B-Rep 回读后未通过 BRepCheck_Analyzer 有效性检查".into());
    }
    let restored_volume = restored[0].volume();
    if !restored_volume.is_finite()
        || (restored_volume - expected_volume).abs() > volume_tolerance {
        return Err(format!(
            "OCCT B-Rep 回读体积校验失败：实际 {:.9} mm³，期望 {:.9} mm³",
            restored_volume, expected_volume
        ));
    }
    Ok(Some(bytes))
}

#[cfg(test)]
mod native_brep_transform_tests {
    use super::*;

    fn geometry(kind: GeometryKind, transform: Affine3A) -> Geometry {
        Geometry {
            kind,
            geo_type: GeometryType::Primitive,
            transform,
            bbox_local: BBox3::default(),
            bbox_world: BBox3::default(),
            color: 0,
            transparency: 0,
            sample_start_angle: 0.0,
            color_name: None,
            color_rgb: 0x80a0c0,
            next: None,
        }
    }

    #[test]
    fn rvm_f32_full_turn_is_normalized_to_occt_full_turn() {
        let rvm_full_turn = std::f32::consts::TAU as f64;
        assert_eq!(normalize_rvm_sweep_angle(rvm_full_turn), Some(std::f64::consts::TAU));
        let partial = 1.25_f64;
        assert_eq!(normalize_rvm_sweep_angle(partial), Some(partial));
        assert_eq!(normalize_rvm_sweep_angle(std::f64::consts::TAU + 2.0e-6), None);
    }

    #[test]
    fn exact_transform_accepts_identity_and_uniform_scale() {
        let identity = Affine3A::IDENTITY;
        let (scale, _, translation) = identity.to_scale_rotation_translation();
        assert!((scale.x - 1.0).abs() < 1.0e-6);
        assert_eq!(translation, Vec3::ZERO);

        let uniform = Affine3A::from_scale(Vec3::splat(2.5));
        let (scale, _, _) = uniform.to_scale_rotation_translation();
        assert!((scale.x - 2.5).abs() < 1.0e-6);
    }

    #[test]
    fn box_cylinder_and_sphere_produce_roundtrip_breps_with_expected_volume() {
        let cases = [
            (GeometryKind::Box(rvm_rs::store::geometry::Box { lengths: [20.0, 30.0, 40.0] }), 24_000.0),
            (GeometryKind::Cylinder(rvm_rs::store::geometry::Cylinder { radius: 5.0, height: 20.0 }), std::f64::consts::PI * 500.0),
            (GeometryKind::Sphere(rvm_rs::store::geometry::Sphere { radius: 10.0 }), (4.0 / 3.0) * std::f64::consts::PI * 1_000.0),
        ];

        for (kind, expected_volume) in cases {
            let model = geometry(kind, Affine3A::IDENTITY);
            let bytes = build_native_brep(&model).expect("native B-Rep construction").expect("supported primitive");
            let solids = Solid::read_brep(&mut std::io::Cursor::new(bytes.as_slice())).expect("B-Rep roundtrip");
            assert_eq!(solids.len(), 1);
            assert!((solids[0].volume() - expected_volume).abs() <= expected_volume.max(1.0) * 1.0e-6);
        }
    }

    #[test]
    fn pyramid_snout_tori_and_both_dishes_roundtrip_as_exact_breps() {
        let cases = [
            (
                GeometryKind::Pyramid(rvm_rs::store::geometry::Pyramid {
                    bottom: [20.0, 30.0], top: [12.0, 10.0],
                    offset: [2.0, -3.0], height: 40.0,
                }),
                40.0 / 6.0 * (2.0 * 600.0 + 20.0 * 10.0 + 12.0 * 30.0 + 2.0 * 120.0),
            ),
            (
                GeometryKind::Snout(rvm_rs::store::geometry::Snout {
                    radius_bottom: 8.0, radius_top: 5.0, height: 25.0,
                    offset_x: 4.0, offset_y: 2.0,
                    bottom_shear_x: 0.0, bottom_shear_y: 0.0,
                    top_shear_x: 0.0, top_shear_y: 0.0,
                }),
                std::f64::consts::PI * 25.0 / 3.0 * (64.0 + 40.0 + 25.0),
            ),
            (
                GeometryKind::CircularTorus(rvm_rs::store::geometry::CircularTorus {
                    offset: 20.0, radius: 4.0, angle: std::f32::consts::TAU,
                }),
                std::f64::consts::PI * 16.0 * 20.0 * std::f64::consts::TAU,
            ),
            (
                GeometryKind::RectangularTorus(rvm_rs::store::geometry::RectangularTorus {
                    inner_radius: 15.0, outer_radius: 25.0, height: 8.0,
                    angle: std::f32::consts::TAU,
                }),
                (625.0 - 225.0) * 8.0 * std::f64::consts::TAU * 0.5,
            ),
            (
                GeometryKind::SphericalDish(rvm_rs::store::geometry::SphericalDish {
                    base_radius: 12.0, height: 5.0,
                }),
                std::f64::consts::PI * 5.0 * (3.0 * 144.0 + 25.0) / 6.0,
            ),
            (
                GeometryKind::EllipticalDish(rvm_rs::store::geometry::EllipticalDish {
                    base_radius: 12.0, height: 5.0,
                }),
                2.0 * std::f64::consts::PI * 144.0 * 5.0 / 3.0,
            ),
            (
                GeometryKind::EllipticalDish(rvm_rs::store::geometry::EllipticalDish {
                    base_radius: 4.0, height: 9.0,
                }),
                2.0 * std::f64::consts::PI * 16.0 * 9.0 / 3.0,
            ),
        ];
        for (kind, expected_volume) in cases {
            let model = geometry(kind, Affine3A::IDENTITY);
            let bytes = build_native_brep(&model).expect("native B-Rep construction").expect("supported analytic geometry");
            let solids = Solid::read_brep(&mut std::io::Cursor::new(bytes.as_slice())).expect("B-Rep roundtrip");
            assert_eq!(solids.len(), 1);
            assert!((solids[0].volume() - expected_volume).abs() <= expected_volume.max(1.0) * 1.0e-5);
        }
    }

    #[test]
    fn sheared_snout_is_not_misrepresented_as_exact() {
        let sheared = geometry(
            GeometryKind::Snout(rvm_rs::store::geometry::Snout {
                radius_bottom: 8.0, radius_top: 5.0, height: 25.0,
                offset_x: 0.0, offset_y: 0.0,
                bottom_shear_x: 0.1, bottom_shear_y: 0.0,
                top_shear_x: 0.0, top_shear_y: 0.0,
            }),
            Affine3A::IDENTITY,
        );
        assert!(build_native_brep(&sheared).expect_err("sheared cap must remain mesh-only").contains("剪切角"));

    }

    fn facet_polygon(points: &[[f32; 3]]) -> rvm_rs::store::geometry::Polygon {
        rvm_rs::store::geometry::Polygon {
            contours: vec![rvm_rs::store::geometry::Contour {
                vertices: points.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect(),
                normals: Vec::new(),
            }],
        }
    }

    fn facet_polygon_with_hole(
        outer: &[[f32; 3]],
        hole: &[[f32; 3]],
    ) -> rvm_rs::store::geometry::Polygon {
        let contour = |points: &[[f32; 3]]| rvm_rs::store::geometry::Contour {
            vertices: points.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect(),
            normals: Vec::new(),
        };
        rvm_rs::store::geometry::Polygon {
            contours: vec![contour(outer), contour(hole)],
        }
    }

    fn through_hole_prism_facet_group() -> rvm_rs::store::geometry::FacetGroup {
        let mut polygons = vec![
            // Top (+Z): outer boundary CCW, hole CW.
            facet_polygon_with_hole(
                &[[-2.,-2.,3.],[2.,-2.,3.],[2.,2.,3.],[-2.,2.,3.]],
                &[[-1.,-1.,3.],[-1.,1.,3.],[1.,1.,3.],[1.,-1.,3.]],
            ),
            // Bottom (-Z): outer boundary CW, hole CCW.
            facet_polygon_with_hole(
                &[[-2.,-2.,0.],[-2.,2.,0.],[2.,2.,0.],[2.,-2.,0.]],
                &[[-1.,-1.,0.],[1.,-1.,0.],[1.,1.,0.],[-1.,1.,0.]],
            ),
        ];
        let side_faces: [&[[f32; 3]]; 8] = [
            // Four outer walls.
            &[[-2.,-2.,0.],[2.,-2.,0.],[2.,-2.,3.],[-2.,-2.,3.]],
            &[[2.,-2.,0.],[2.,2.,0.],[2.,2.,3.],[2.,-2.,3.]],
            &[[2.,2.,0.],[-2.,2.,0.],[-2.,2.,3.],[2.,2.,3.]],
            &[[-2.,2.,0.],[-2.,-2.,0.],[-2.,-2.,3.],[-2.,2.,3.]],
            // Four walls facing into the through-hole.
            &[[-1.,-1.,0.],[-1.,-1.,3.],[1.,-1.,3.],[1.,-1.,0.]],
            &[[1.,-1.,0.],[1.,-1.,3.],[1.,1.,3.],[1.,1.,0.]],
            &[[1.,1.,0.],[1.,1.,3.],[-1.,1.,3.],[-1.,1.,0.]],
            &[[-1.,1.,0.],[-1.,1.,3.],[-1.,-1.,3.],[-1.,-1.,0.]],
        ];
        polygons.extend(side_faces.iter().map(|points| facet_polygon(points)));
        rvm_rs::store::geometry::FacetGroup { polygons }
    }

    fn cube_facet_group() -> rvm_rs::store::geometry::FacetGroup {
        let faces: [&[[f32; 3]]; 6] = [
            &[[0.,0.,0.],[0.,3.,0.],[2.,3.,0.],[2.,0.,0.]],
            &[[0.,0.,4.],[2.,0.,4.],[2.,3.,4.],[0.,3.,4.]],
            &[[0.,0.,0.],[0.,0.,4.],[0.,3.,4.],[0.,3.,0.]],
            &[[2.,0.,0.],[2.,3.,0.],[2.,3.,4.],[2.,0.,4.]],
            &[[0.,0.,0.],[2.,0.,0.],[2.,0.,4.],[0.,0.,4.]],
            &[[0.,3.,0.],[0.,3.,4.],[2.,3.,4.],[2.,3.,0.]],
        ];
        rvm_rs::store::geometry::FacetGroup {
            polygons: faces.iter().map(|points| facet_polygon(points)).collect(),
        }
    }

    #[test]
    fn closed_facet_group_sews_to_exact_solid_and_roundtrips() {
        let model = geometry(GeometryKind::FacetGroup(cube_facet_group()), Affine3A::IDENTITY);
        let bytes = build_native_brep(&model).expect("closed manifold facets").expect("closed shell");
        let solids = Solid::read_brep(&mut std::io::Cursor::new(bytes.as_slice())).expect("B-Rep roundtrip");
        assert_eq!(solids.len(), 1);
        assert!((solids[0].volume() - 24.0).abs() < 1.0e-5);
    }

    #[test]
    fn facet_group_with_through_hole_builds_exact_brep() {
        let model = geometry(
            GeometryKind::FacetGroup(through_hole_prism_facet_group()),
            Affine3A::IDENTITY,
        );
        let bytes = build_native_brep(&model)
            .expect("closed shell with a through-hole")
            .expect("through-hole FacetGroup should become exact B-Rep");
        let solids = Solid::read_brep(&mut std::io::Cursor::new(bytes.as_slice()))
            .expect("through-hole B-Rep roundtrip");
        assert_eq!(solids.len(), 1);
        // (4*4 - 2*2) * 3 = 36; filling the hole would incorrectly yield 48.
        assert!((solids[0].volume() - 36.0).abs() < 1.0e-5);
    }

    #[test]
    fn facet_group_hole_with_wrong_winding_is_rejected() {
        let mut group = through_hole_prism_facet_group();
        group.polygons[0].contours[1].vertices.reverse();
        let model = geometry(GeometryKind::FacetGroup(group), Affine3A::IDENTITY);
        let error = build_native_brep(&model)
            .expect_err("hole winding must match the face-normal convention");
        assert!(error.contains("孔洞轮廓") && error.contains("顺时针"), "{error}");
    }

    fn append_translated_facets(
        target: &mut rvm_rs::store::geometry::FacetGroup,
        source: &rvm_rs::store::geometry::FacetGroup,
        offset: [f32; 3],
    ) {
        for polygon in &source.polygons {
            let mut polygon = polygon.clone();
            for contour in &mut polygon.contours {
                for vertex in &mut contour.vertices {
                    vertex.x += offset[0];
                    vertex.y += offset[1];
                    vertex.z += offset[2];
                }
            }
            target.polygons.push(polygon);
        }
    }

    #[test]
    fn disconnected_facet_group_shells_are_rejected() {
        let mut group = cube_facet_group();
        append_translated_facets(&mut group, &cube_facet_group(), [10.0, 0.0, 0.0]);
        let model = geometry(GeometryKind::FacetGroup(group), Affine3A::IDENTITY);
        let error = build_native_brep(&model)
            .expect_err("disconnected shells must not be collapsed into one solid");
        assert!(
            error.contains("不是闭合且定向一致") || error.contains("多个 shell") || error.contains("more than one shell"),
            "{error}"
        );
    }

    #[test]
    fn vertex_touching_shells_are_rejected_as_non_manifold() {
        let mut group = cube_facet_group();
        // The second cube touches the first at exactly one corner, without
        // sharing an edge. Every edge still has two uses; the vertex link
        // check must detect the two disconnected local fans.
        append_translated_facets(&mut group, &cube_facet_group(), [2.0, 3.0, 4.0]);
        let model = geometry(GeometryKind::FacetGroup(group), Affine3A::IDENTITY);
        let error = build_native_brep(&model)
            .expect_err("two shells touching at a vertex are not a 2-manifold");
        assert!(
            error.contains("邻接环分裂") || error.contains("多个 shell") || error.contains("二流形顶点"),
            "{error}"
        );
    }

    #[test]
    fn duplicate_facet_is_rejected_by_edge_incidence() {
        let mut group = cube_facet_group();
        group.polygons.push(group.polygons[0].clone());
        let model = geometry(GeometryKind::FacetGroup(group), Affine3A::IDENTITY);
        let error = build_native_brep(&model)
            .expect_err("duplicate faces must not be sewn into a solid");
        assert!(error.contains("边") && error.contains("出现"), "{error}");
    }

    #[test]
    fn t_junction_facet_group_is_rejected() {
        let mut group = cube_facet_group();
        group.polygons[0].contours[0].vertices.insert(
            1,
            Vec3::new(0.0, 1.5, 0.0),
        );
        let model = geometry(GeometryKind::FacetGroup(group), Affine3A::IDENTITY);
        let error = build_native_brep(&model)
            .expect_err("unsplit adjacent edge must reveal a T-junction");
        assert!(error.contains("边") && error.contains("出现"), "{error}");
    }

    #[test]
    fn open_facet_group_remains_mesh_only() {
        let mut group = cube_facet_group();
        group.polygons.pop();
        let model = geometry(GeometryKind::FacetGroup(group), Affine3A::IDENTITY);
        let error = build_native_brep(&model).expect_err("open shell must not become a solid");
        assert!(error.contains("闭合且定向一致") || error.contains("闭合实体"), "{error}");
    }

    #[test]
    fn inconsistently_oriented_facet_group_is_rejected() {
        let mut group = cube_facet_group();
        group.polygons[0].contours[0].vertices.reverse();
        let model = geometry(GeometryKind::FacetGroup(group), Affine3A::IDENTITY);
        let error = build_native_brep(&model).expect_err("same-direction shared edges are invalid");
        assert!(error.contains("方向和为"), "{error}");
    }

    #[test]
    fn self_intersecting_facet_group_contour_is_rejected() {
        let bow_tie = [
            [0., 0., 0.],
            [4., 4., 0.],
            [0., 4., 0.],
            [3., 0., 0.],
            [4., 0., 0.],
        ];
        let group = rvm_rs::store::geometry::FacetGroup {
            polygons: vec![facet_polygon(&bow_tie)],
        };
        let model = geometry(GeometryKind::FacetGroup(group), Affine3A::IDENTITY);
        let error = build_native_brep(&model)
            .expect_err("self-intersecting planar contour must remain mesh-only");
        assert!(error.contains("自交或自接触"), "{error}");
    }

    #[test]
    fn non_planar_facet_group_face_is_rejected() {
        let mut group = cube_facet_group();
        group.polygons[1].contours[0].vertices[2].z += 0.01;
        let model = geometry(GeometryKind::FacetGroup(group), Affine3A::IDENTITY);
        let error = build_native_brep(&model).expect_err("non-planar polygon cannot be represented as a plane");
        assert!(error.contains("不是平面轮廓"), "{error}");
    }

    #[test]
    fn exact_brep_applies_world_rotation_translation_and_uniform_scale() {
        let translation = Vec3::new(120.0, -35.0, 18.0);
        let rotation = Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);
        let scale = 2.5;
        let transform = Affine3A::from_scale_rotation_translation(
            Vec3::splat(scale),
            rotation,
            translation,
        );
        let model = geometry(
            GeometryKind::Box(rvm_rs::store::geometry::Box {
                lengths: [20.0, 30.0, 40.0],
            }),
            transform,
        );

        let bytes = build_native_brep(&model)
            .expect("transformed primitive must build exact B-Rep")
            .expect("box is an exact analytic primitive");
        let solids = Solid::read_brep(&mut std::io::Cursor::new(bytes.as_slice()))
            .expect("transformed B-Rep must roundtrip");
        assert_eq!(solids.len(), 1);

        let expected_volume = 20.0 * 30.0 * 40.0 * (scale as f64).powi(3);
        assert!(
            (solids[0].volume() - expected_volume).abs() <= expected_volume * 1.0e-6,
            "unexpected transformed volume: {}",
            solids[0].volume()
        );

        let expected_center = DVec3::new(
            translation.x as f64,
            translation.y as f64,
            translation.z as f64,
        );
        assert!(
            solids[0].center().distance(expected_center) < 1.0e-5,
            "B-Rep center {:?} does not match world translation {:?}",
            solids[0].center(),
            expected_center
        );
    }

    #[test]
    fn non_uniform_scale_is_rejected_instead_of_approximated() {
        let model = geometry(
            GeometryKind::Box(rvm_rs::store::geometry::Box { lengths: [10.0, 20.0, 30.0] }),
            Affine3A::from_scale(Vec3::new(1.0, 2.0, 1.0)),
        );
        let error = build_native_brep(&model).expect_err("non-uniform scale must be rejected");
        assert!(error.contains("非均匀缩放"));
    }
}

struct ImportVisitor {
    models: Vec<ImportedModel>,
    names: Vec<String>,
    keys: Vec<String>,
    file_name: String,
    next_face_id: u64,
    error: Option<String>,
}

impl Default for ImportVisitor {
    fn default() -> Self {
        Self {
            models: Vec::new(),
            names: Vec::new(),
            keys: Vec::new(),
            file_name: "RVM 文档".to_string(),
            next_face_id: 0,
            error: None,
        }
    }
}

impl Visitor for ImportVisitor {
    fn visit_node(&mut self, node_id: NodeId, node: &Node, store: &mut Store) {
        // CNTB Group translations are retained as hierarchy metadata by RVM,
        // but primitive placement is already encoded in each PRIM transform.
        // Applying Group translations here double-translates nested geometry.
        let name = match &node.kind {
            // File.info is descriptive metadata, not a display name. It may
            // contain a long header string; use the source filename instead.
            NodeKind::File(_) => self.file_name.clone(),
            NodeKind::Model(model) => store.get_string(model.name).to_owned(),
            NodeKind::Group(group) => store.get_string(group.name).to_owned(),
        };

        self.names.push(name);
        self.keys.push(format!("rvm-node:{node_id:?}"));
    }

    fn visit_geometry(
        &mut self,
        _geometry_id: GeometryId,
        geometry: &Geometry,
        _store: &mut Store,
    ) {
        if self.error.is_some() {
            return;
        }

        let triangulation = match &geometry.kind {
            GeometryKind::Pyramid(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::Box(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::RectangularTorus(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::CircularTorus(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::EllipticalDish(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::SphericalDish(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::Snout(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::Cylinder(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::Sphere(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::Line(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::FacetGroup(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
        };

        if triangulation.vertices.len() % 3 != 0
            || triangulation.indices.len() < 3
            || triangulation.indices.len() % 3 != 0
        {
            self.error = Some("RVM 几何细分结果格式无效".to_string());
            return;
        }

        // PRIM transform contains the geometry's placement and scale.
        // Do not compose CNTB Group translations into it.
        let world = geometry.transform;
        let positions: Vec<Vec3> = triangulation
            .vertices
            .chunks_exact(3)
            .map(|v| world.transform_point3(Vec3::new(v[0], v[1], v[2])))
            .collect();

        if triangulation.indices.iter().any(|&index| index as usize >= positions.len()) {
            self.error = Some("RVM 几何索引超出顶点范围".to_string());
            return;
        }

        let mut local_normals: Vec<Vec3> = if triangulation.normals.len() == triangulation.vertices.len() {
            triangulation.normals
                .chunks_exact(3)
                .map(|n| Vec3::new(n[0], n[1], n[2]))
                .collect()
        } else {
            vec![Vec3::ZERO; positions.len()]
        };

        if triangulation.normals.len() != triangulation.vertices.len() {
            for triangle in triangulation.indices.chunks_exact(3) {
                let (a, b, c) = (
                    triangle[0] as usize,
                    triangle[1] as usize,
                    triangle[2] as usize,
                );
                let va = Vec3::new(
                    triangulation.vertices[a * 3],
                    triangulation.vertices[a * 3 + 1],
                    triangulation.vertices[a * 3 + 2],
                );
                let vb = Vec3::new(
                    triangulation.vertices[b * 3],
                    triangulation.vertices[b * 3 + 1],
                    triangulation.vertices[b * 3 + 2],
                );
                let vc = Vec3::new(
                    triangulation.vertices[c * 3],
                    triangulation.vertices[c * 3 + 1],
                    triangulation.vertices[c * 3 + 2],
                );
                let normal = (vb - va).cross(vc - va).normalize_or_zero();
                local_normals[a] += normal;
                local_normals[b] += normal;
                local_normals[c] += normal;
            }
        }

        // Normals are covectors: non-uniformly scaled or sheared RVM transforms
        // must use the inverse-transpose matrix, not the position transform.
        let normal_matrix = world.matrix3.inverse().transpose();
        let normals: Vec<DVec3> = local_normals
            .into_iter()
            .map(|normal| {
                let transformed = (normal_matrix * normal).normalize_or_zero();
                DVec3::new(transformed.x as f64, transformed.y as f64, transformed.z as f64)
            })
            .collect();

        let vertices: Vec<DVec3> = positions
            .iter()
            .map(|point| DVec3::new(point.x as f64, point.y as f64, point.z as f64))
            .collect();

        if vertices.is_empty() || vertices.iter().any(|point| !point.is_finite()) {
            self.error = Some("RVM 几何包含空顶点或非有限坐标".to_string());
            return;
        }

        let mut min = DVec3::splat(f64::INFINITY);
        let mut max = DVec3::splat(f64::NEG_INFINITY);
        for point in &vertices {
            min = min.min(*point);
            max = max.max(*point);
        }

        let face_id = self.next_face_id;
        self.next_face_id = self.next_face_id.saturating_add(1);
        let color = geometry.color_rgb;
        let mesh = Mesh {
            vertices,
            normals,
            indices: triangulation.indices.iter().map(|&index| index as usize).collect(),
            face_ids: vec![face_id; triangulation.indices.len() / 3],
            colormap: std::collections::HashMap::from([(
                face_id,
                Color {
                    r: ((color >> 16) & 0xff) as f32 / 255.0,
                    g: ((color >> 8) & 0xff) as f32 / 255.0,
                    b: (color & 0xff) as f32 / 255.0,
                },
            )]),
            edges: Vec::new(),
        };

        let (hierarchy, hierarchy_keys): (Vec<_>, Vec<_>) = self.names.iter().zip(&self.keys)
            .filter(|(name, _)| !name.is_empty())
            .map(|(name, key)| (name.clone(), key.clone()))
            .unzip();
        let name = format!("Geometry {}", face_id + 1);
        let (brep, brep_error) = match build_native_brep(geometry) {
            Ok(Some(bytes)) => (Some(bytes), None),
            Ok(None) => (None, None),
            Err(error) => (None, Some(error)),
        };

        self.models.push(ImportedModel {
            hierarchy,
            hierarchy_keys,
            name,
            bounds: [min, max],
            mesh,
            brep,
            brep_error,
        });
    }

    fn leave_node(&mut self, _node_id: NodeId, _node: &Node, _store: &mut Store) {
        self.names.pop();
        self.keys.pop();
    }
}

pub fn import(path: &Path) -> Result<Vec<ImportedModel>, String> {
    let file = File::open(path)
        .map_err(|error| format!("打开 RVM 文件失败：{error}"))?;
    let mmap = unsafe { Mmap::map(&file) }
        .map_err(|error| format!("映射 RVM 文件失败：{error}"))?;

    let mut store = Store::new();
    parse_rvm(&mmap, &mut store)
        .map_err(|error| format!("RVM Rust 解析失败：{error}"))?;

    apply_attribute_sidecars(path, &mut store)?;

    let mut visitor = ImportVisitor {
        file_name: path.file_name()
            .and_then(|name| name.to_str())
            .filter(|name| !name.is_empty())
            .unwrap_or("RVM 文档")
            .to_string(),
        ..ImportVisitor::default()
    };
    traverse(&mut store, &mut visitor);

    if let Some(error) = visitor.error {
        return Err(error);
    }
    if visitor.models.is_empty() {
        return Err("RVM 文件已解析，但没有生成可显示的三角网格".to_string());
    }

    Ok(visitor.models)
}

fn apply_attribute_sidecars(path: &Path, store: &mut Store) -> Result<(), String> {
    for extension in ["att", "txt"] {
        let sidecar = path.with_extension(extension);
        if !sidecar.is_file() {
            continue;
        }
        let content = std::fs::read_to_string(&sidecar)
            .map_err(|error| format!("读取 RVM 属性文件 {} 失败：{error}", sidecar.display()))?;
        attach_attributes(&content, store);
    }
    Ok(())
}

fn attach_attributes(content: &str, store: &mut Store) {
    let mut stack: Vec<(usize, NodeId)> = Vec::new();
    let mut used = HashSet::new();

    for line in content.lines() {
        if line.trim().is_empty() {
            continue;
        }
        let indent = line.chars().take_while(|ch| ch.is_whitespace()).count();
        let trimmed = line.trim();

        if let Some(raw_name) = trimmed.strip_prefix("NEW") {
            let name = raw_name.trim().trim_matches(|ch| ch == '\'' || ch == '"');
            while let Some((parent_indent, _)) = stack.last().copied() {
                if parent_indent < indent {
                    break;
                }
                stack.pop();
            }

            let target = if let Some((_, parent)) = stack.last().copied() {
                find_child_group(store, parent, name, &used)
            } else {
                find_group_in_roots(store, name, &used)
            };

            if let Some(node_id) = target {
                used.insert(node_id);
                stack.push((indent, node_id));
            }
        } else if trimmed == "END" {
            stack.pop();
        } else if trimmed.contains(":=") {
            let Some((_, node_id)) = stack.last().copied() else {
                continue;
            };
            let pairs: Vec<(String, String)> = trimmed
                .split("&end&")
                .filter_map(|part| {
                    let (key, value) = part.trim().split_once(":=")?;
                    Some((
                        key.trim().to_string(),
                        value.trim().trim_matches(|ch| ch == '\'' || ch == '"').to_string(),
                    ))
                })
                .collect();

            let interned: Vec<(rvm_rs::store::StringId, rvm_rs::store::StringId)> = pairs
                .iter()
                .map(|(key, value)| (store.intern_string(key), store.intern_string(value)))
                .collect();

            if let Some(node) = store.get_node_mut(node_id) {
                if let NodeKind::Group(group) = &mut node.kind {
                    group.attributes.extend(
                        interned.into_iter().map(|(key, value)| Attribute { key, value }),
                    );
                }
            }
        }
    }
}

fn find_group_in_roots(store: &Store, name: &str, used: &HashSet<NodeId>) -> Option<NodeId> {
    for &root in store.roots() {
        if let Some(found) = find_group_recursive(store, root, name, used) {
            return Some(found);
        }
    }
    None
}

fn find_group_recursive(
    store: &Store,
    node_id: NodeId,
    name: &str,
    used: &HashSet<NodeId>,
) -> Option<NodeId> {
    let node = store.get_node(node_id)?;
    if let NodeKind::Group(group) = &node.kind {
        if !used.contains(&node_id) && store.get_string(group.name) == name {
            return Some(node_id);
        }
    }

    let mut child = node.first_child;
    while let Some(child_id) = child {
        if let Some(found) = find_group_recursive(store, child_id, name, used) {
            return Some(found);
        }
        child = store.get_node(child_id).and_then(|child_node| child_node.next);
    }
    None
}

fn find_child_group(
    store: &Store,
    parent: NodeId,
    name: &str,
    used: &HashSet<NodeId>,
) -> Option<NodeId> {
    let mut child = store.get_node(parent).and_then(|node| node.first_child);
    while let Some(child_id) = child {
        if !used.contains(&child_id) {
            if let Some(node) = store.get_node(child_id) {
                if let NodeKind::Group(group) = &node.kind {
                    if store.get_string(group.name) == name {
                        return Some(child_id);
                    }
                }
            }
        }
        child = store.get_node(child_id).and_then(|node| node.next);
    }
    None
}
