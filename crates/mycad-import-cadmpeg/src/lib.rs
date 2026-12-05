use cadrum::{DVec3, Mesh};
use cadmpeg_codec_inventor::InventorCodec;
use cadmpeg_codec_sldprt::SldprtCodec;
use cadmpeg_ir::{
    codec::{Codec, DecodeOptions},
    document::CadIr,
    ids::{BodyId, ProductDefinitionId},
    products::{Occurrence, ProductDefinition},
    topology::{Body, Color as IrColor},
    transform::Transform,
};
use cadmpeg_tessellate::{Options, Tessellator};
use mycad_import_types::ImportedModel;
use std::{
    collections::{HashMap, HashSet},
    fs,
    hash::{Hash, Hasher},
    io::Cursor,
    path::Path,
};

const TESSELLATION_OPTIONS: Options = Options {
    chord: 0.05,
    angle: 0.20,
    pcurve_tolerance: None,
    max_vertices: 200_000,
};

pub fn import(path: &Path) -> Result<Vec<ImportedModel>, String> {
    let extension = path.extension().and_then(|value| value.to_str())
        .unwrap_or_default().to_ascii_lowercase();
    let bytes = fs::read(path).map_err(|error| format!("读取 CAD 文件失败：{error}"))?;
    let started = std::time::Instant::now();

    let decoded = match extension.as_str() {
        "ipt" | "iam" => InventorCodec.decode(&mut Cursor::new(&bytes), &DecodeOptions::default())
            .map_err(|error| format!("Inventor 解码失败：{error}"))?,
        "sldprt" | "sldasm" => SldprtCodec.decode(&mut Cursor::new(&bytes), &DecodeOptions::default())
            .map_err(|error| format!("SolidWorks 解码失败：{error}"))?,
        _ => return Err(format!("不支持的 cadmpeg 文件扩展名：.{extension}")),
    };
    let (ir, report, _fidelity) = decoded.into_parts();
    if ir.geometry.bodies.is_empty() || ir.geometry.faces.is_empty() {
        let details = report.losses().iter()
            .take(8)
            .map(|loss| loss.message.as_str())
            .collect::<Vec<_>>()
            .join("；");
        return Err(if details.is_empty() {
            "cadmpeg 已识别文件，但没有输出可三角化的 B-rep 面。".into()
        } else {
            format!("cadmpeg 未输出可显示的 B-rep 面：{details}")
        });
    }

    let models = convert_document(&ir, path.file_name().and_then(|name| name.to_str()).unwrap_or("CAD 文档"))?;
    if models.is_empty() {
        return Err("cadmpeg 已完成解码，但没有生成可显示的实体网格。".into());
    }
    eprintln!(
        "MYcad cadmpeg import: .{extension}, {} bodies, {} faces, {} display meshes, {:.2}s",
        ir.geometry.bodies.len(),
        ir.geometry.faces.len(),
        models.len(),
        started.elapsed().as_secs_f32(),
    );
    Ok(models)
}

fn convert_document(ir: &CadIr, document_name: &str) -> Result<Vec<ImportedModel>, String> {
    let mut tessellator = Tessellator::new(ir, TESSELLATION_OPTIONS);
    let mut output = Vec::new();
    let mut stack = HashSet::<String>::new();
    let mut definitions_seen = HashSet::<String>::new();

    let definitions = &ir.model.product_definitions;
    let occurrences = &ir.model.occurrences;
    let definition_by_id: HashMap<&str, &ProductDefinition> =
        definitions.iter().map(|definition| (definition.id.as_str(), definition)).collect();
    let occurrence_by_id: HashMap<&str, &Occurrence> =
        occurrences.iter().map(|occurrence| (occurrence.id.as_str(), occurrence)).collect();

    let roots: Vec<&ProductDefinition> = definitions.iter().filter(|definition| definition.is_root()).collect();
    if !roots.is_empty() {
        for root in roots {
            let mut hierarchy = vec![document_name.to_string()];
            let mut keys = vec!["cadmpeg-document".to_string()];
            walk_definition(
                ir, &mut tessellator, root, Transform::identity(),
                &mut hierarchy, &mut keys, &definition_by_id, &occurrence_by_id,
                &mut stack, &mut definitions_seen, &mut output,
            )?;
        }
    } else {
        // Some part decoders state bodies without a product-definition root.
        for body in &ir.geometry.bodies {
            emit_body(ir, &mut tessellator, body, Transform::identity(),
                vec![document_name.to_string(), body_display_name(body)],
                vec!["cadmpeg-document".into(), format!("body:{}", body.id.as_str())],
                &mut output)?;
        }
    }

    // A decoder may leave valid bodies unowned by any product definition.
    let emitted: HashSet<String> = output.iter().map(|model| {
        model.hierarchy_keys.last().cloned().unwrap_or_default()
    }).collect();
    for body in &ir.geometry.bodies {
        let key = format!("body:{}", body.id.as_str());
        if !emitted.contains(&key) {
            emit_body(ir, &mut tessellator, body, Transform::identity(),
                vec![document_name.to_string(), body_display_name(body)],
                vec!["cadmpeg-document".into(), key], &mut output)?;
        }
    }
    Ok(output)
}

#[allow(clippy::too_many_arguments)]
fn walk_definition(
    ir: &CadIr,
    tessellator: &mut Tessellator<'_>,
    definition: &ProductDefinition,
    parent_transform: Transform,
    hierarchy: &mut Vec<String>,
    hierarchy_keys: &mut Vec<String>,
    definition_by_id: &HashMap<&str, &ProductDefinition>,
    occurrence_by_id: &HashMap<&str, &Occurrence>,
    stack: &mut HashSet<String>,
    definitions_seen: &mut HashSet<String>,
    output: &mut Vec<ImportedModel>,
) -> Result<(), String> {
    let definition_key = definition.id.as_str().to_string();
    if !stack.insert(definition_key.clone()) {
        return Err(format!("cadmpeg 装配结构存在循环引用：{definition_key}"));
    }
    definitions_seen.insert(definition_key.clone());

    for body_id in &definition.bodies {
        if let Some(body) = ir.geometry.bodies.iter().find(|body| body.id == *body_id) {
            let name = body_display_name(body);
            hierarchy.push(name);
            hierarchy_keys.push(format!("body:{}", body.id.as_str()));
            emit_body(ir, tessellator, body, parent_transform, hierarchy.clone(), hierarchy_keys.clone(), output)?;
            hierarchy.pop();
            hierarchy_keys.pop();
        }
    }

    for occurrence_id in &definition.occurrences {
        let Some(occurrence) = occurrence_by_id.get(occurrence_id.as_str()).copied() else {
            continue;
        };
        if occurrence.suppressed == Some(true) || occurrence.visible == Some(false) {
            continue;
        }
        let Some(child) = definition_by_id.get(occurrence.prototype.as_str()).copied() else {
            continue;
        };
        let occurrence_transform = occurrence.transform.unwrap_or_else(Transform::identity);
        let composed = parent_transform.compose(occurrence_transform)
            .map_err(|error| format!("装配实例变换合成失败：{error}"))?;
        let name = occurrence.name.clone()
            .or_else(|| child.label.clone())
            .or_else(|| child.source_name.clone())
            .or_else(|| child.title.clone())
            .unwrap_or_else(|| child.id.as_str().to_string());
        hierarchy.push(name);
        hierarchy_keys.push(format!("occurrence:{}", occurrence.id.as_str()));
        walk_definition(
            ir, tessellator, child, composed, hierarchy, hierarchy_keys,
            definition_by_id, occurrence_by_id, stack, definitions_seen, output,
        )?;
        hierarchy.pop();
        hierarchy_keys.pop();
    }

    stack.remove(&definition_key);
    Ok(())
}

fn emit_body(
    ir: &CadIr,
    tessellator: &mut Tessellator<'_>,
    body: &Body,
    parent_transform: Transform,
    hierarchy: Vec<String>,
    hierarchy_keys: Vec<String>,
    output: &mut Vec<ImportedModel>,
) -> Result<(), String> {
    if body.visible == Some(false) {
        return Ok(());
    }
    let body_transform = parent_transform.compose(body.transform.unwrap_or_else(Transform::identity))
        .map_err(|error| format!("实体变换合成失败：{error}"))?;
    let rows = body_transform.affine_rows();
    let orientation = body_transform.orientation().unwrap_or(1.0);

    let shell_ids: HashSet<&str> = ir.geometry.shells.iter()
        .filter(|shell| ir.geometry.regions.iter().any(|region| region.id == shell.region && region.body == body.id))
        .map(|shell| shell.id.as_str())
        .collect();

    let mut mesh = Mesh {
        vertices: Vec::new(),
        normals: Vec::new(),
        indices: Vec::new(),
        face_ids: Vec::new(),
        colormap: HashMap::new(),
        edges: Vec::new(),
    };
    let body_color = body.color.map(ir_color_to_cadrum);
    for face in ir.geometry.faces.iter().filter(|face| shell_ids.contains(face.shell.as_str())) {
        let face_mesh = match tessellator.face(&face.id) {
            Ok(mesh) => mesh,
            Err(refusal) => {
                eprintln!("cadmpeg tessellation skipped face {}: {}", face.id.as_str(), refusal);
                continue;
            }
        };
        if face_mesh.positions.is_empty() || face_mesh.triangles.is_empty() {
            continue;
        }
        let base = mesh.vertices.len();
        let face_id = stable_face_id(face.id.as_str());
        if let Some(color) = body_color {
            mesh.colormap.insert(face_id, color);
        }
        for point in &face_mesh.positions {
            let p = transform_point(rows, [point.x, point.y, point.z]);
            mesh.vertices.push(DVec3::new(p[0], p[1], p[2]));
        }
        for normal in &face_mesh.normals {
            let n = transform_vector(rows, [normal.x, normal.y, normal.z]);
            let n = DVec3::new(n[0], n[1], n[2]).normalize_or_zero();
            mesh.normals.push(n);
        }
        for triangle in &face_mesh.triangles {
            let [a, b, c] = *triangle;
            if a >= face_mesh.positions.len() || b >= face_mesh.positions.len() || c >= face_mesh.positions.len() {
                return Err(format!("cadmpeg 面 {} 的三角索引越界", face.id.as_str()));
            }
            let tri = if orientation < 0.0 { [c, b, a] } else { [a, b, c] };
            mesh.indices.extend(tri.map(|index| base + index));
            mesh.face_ids.push(face_id);
        }
        for coedge in &face_mesh.coedges {
            if coedge.points.len() < 2 { continue; }
            if !mesh.edges.is_empty() { mesh.edges.push(DVec3::NAN); }
            for point in &coedge.points {
                let p = transform_point(rows, [point.x, point.y, point.z]);
                mesh.edges.push(DVec3::new(p[0], p[1], p[2]));
            }
        }
    }
    if mesh.indices.is_empty() {
        return Ok(());
    }
    let (min, max) = mesh.vertices.iter().fold(
        (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
        |(min, max), point| (min.min(*point), max.max(*point)),
    );
    output.push(ImportedModel {
        hierarchy,
        hierarchy_keys,
        name: body_display_name(body),
        bounds: [min, max],
        mesh,
    });
    Ok(())
}

fn transform_point(rows: [[f64; 4]; 3], point: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|row| {
        rows[row][0] * point[0] + rows[row][1] * point[1] + rows[row][2] * point[2] + rows[row][3]
    })
}

fn transform_vector(rows: [[f64; 4]; 3], vector: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|row| {
        rows[row][0] * vector[0] + rows[row][1] * vector[1] + rows[row][2] * vector[2]
    })
}

fn stable_face_id(value: &str) -> u64 {
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    value.hash(&mut hasher);
    hasher.finish()
}

fn ir_color_to_cadrum(color: IrColor) -> cadrum::Color {
    cadrum::Color { r: color.r() as f32, g: color.g() as f32, b: color.b() as f32 }
}

fn body_display_name(body: &Body) -> String {
    body.name.clone().unwrap_or_else(|| body.id.as_str().to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn affine_point_transform_applies_translation_once() {
        let transform = Transform::affine([
            [1.0, 0.0, 0.0, 12.0],
            [0.0, 1.0, 0.0, -4.0],
            [0.0, 0.0, 1.0, 8.0],
        ]).unwrap();
        assert_eq!(transform_point(transform.affine_rows(), [1.0, 2.0, 3.0]), [13.0, -2.0, 11.0]);
    }
}
