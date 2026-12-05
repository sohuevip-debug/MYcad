use cadrum::{DVec3, Mesh};
use cadmpeg_codec_inventor::InventorCodec;
use cadmpeg_codec_sldprt::SldprtCodec;
use cadmpeg_ir::{
    appearance::AppearanceTarget,
    codec::{Codec, DecodeOptions},
    design::selection::{OccurrencePath, StepRef},
    document::CadIr,
    math::Vector3,
    products::{Occurrence, ProductDefinition, Storage},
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
    path::{Path, PathBuf},
};

const TESSELLATION_OPTIONS: Options = Options {
    chord: 0.05,
    angle: 0.20,
    pcurve_tolerance: None,
    max_vertices: 200_000,
};

#[derive(Clone, Default)]
pub struct ImportOutput {
    pub models: Vec<ImportedModel>,
    pub diagnostics: Vec<String>,
}

pub fn import(path: &Path) -> Result<Vec<ImportedModel>, String> {
    import_with_diagnostics(path).map(|output| output.models)
}

pub fn import_with_diagnostics(path: &Path) -> Result<ImportOutput, String> {
    import_with_configuration(path, None)
}

/// Import a SolidWorks document using a requested root configuration.
/// External SolidWorks references use the configuration stored on each occurrence.
pub fn import_with_configuration(
    path: &Path,
    configuration: Option<&str>,
) -> Result<ImportOutput, String> {
    import_recursive(path, configuration, &mut HashSet::new(), &mut HashMap::new())
}

fn import_recursive(
    path: &Path,
    configuration: Option<&str>,
    active_paths: &mut HashSet<PathBuf>,
    cache: &mut HashMap<(PathBuf, Option<String>), ImportOutput>,
) -> Result<ImportOutput, String> {
    let canonical_path = fs::canonicalize(path)
        .map_err(|error| format!("CAD 文件路径无法解析：{}：{error}", path.display()))?;
    let cache_key = (canonical_path.clone(), configuration.map(str::to_owned));
    if let Some(cached) = cache.get(&cache_key) {
        return Ok(cached.clone());
    }
    if !active_paths.insert(canonical_path.clone()) {
        return Err(format!("CAD 装配外部引用存在循环：{}", canonical_path.display()));
    }
    let result = (|| {
    let path = canonical_path.as_path();
    let extension = path.extension().and_then(|value| value.to_str())
        .unwrap_or_default().to_ascii_lowercase();
    let bytes = fs::read(path).map_err(|error| format!("读取 CAD 文件失败：{error}"))?;
    let started = std::time::Instant::now();

    let mut decode_options = DecodeOptions::default();
    decode_options.configuration = configuration.map(str::to_owned);
    let decoded = match extension.as_str() {
        "ipt" | "iam" => InventorCodec.decode(&mut Cursor::new(&bytes), &DecodeOptions::default())
            .map_err(|error| format!("Inventor 解码失败：{error}"))?,
        "sldprt" | "sldasm" => SldprtCodec.decode(&mut Cursor::new(&bytes), &decode_options)
            .map_err(|error| format!("SolidWorks 解码失败：{error}"))?,
        _ => return Err(format!("不支持的 cadmpeg 文件扩展名：.{extension}")),
    };
    let (ir, report, _fidelity) = decoded.into_parts();
    let document_name = path.file_name().and_then(|name| name.to_str()).unwrap_or("CAD 文档");
    let mut diagnostics = report.losses.iter()
        .take(32)
        .map(|loss| format!("{} - {:?}: {}", document_name, loss.severity, loss.message))
        .collect::<Vec<_>>();
    let mut models = convert_document(&ir, document_name)?;
    let local_mesh_count = models.len();
    resolve_external_occurrences(
        &ir,
        path,
        &mut HashSet::new(),
        &mut Vec::new(),
        &mut Vec::new(),
        active_paths,
        cache,
        &mut models,
        &mut diagnostics,
    )?;
    if models.is_empty() {
        let details = report.losses.iter()
            .take(8)
            .map(|loss| loss.message.as_str())
            .collect::<Vec<_>>()
            .join("；");
        let assembly = ir.model.occurrences.len();
        let base = if extension == "iam" || extension == "sldasm" {
            format!(
                "已识别装配文档：{} 个产品定义、{} 个装配实例，但没有解析出可显示的本地或外部零件几何。",
                ir.model.product_definitions.len(),
                assembly,
            )
        } else {
            "cadmpeg 已识别文件，但没有输出可三角化的 B-rep 面。".into()
        };
        return Err(if details.is_empty() { base } else { format!("{base} 解码诊断：{details}") });
    }
    eprintln!(
        "MYcad cadmpeg import: .{extension}, {} bodies, {} faces, {} local meshes, {} total meshes, {:.2}s",
        ir.geometry.bodies.len(),
        ir.geometry.faces.len(),
        local_mesh_count,
        models.len(),
        started.elapsed().as_secs_f32(),
    );
    Ok(ImportOutput { models, diagnostics })
    })();
    active_paths.remove(&canonical_path);
    let imported = result?;
    cache.insert(cache_key, imported.clone());
    Ok(imported)
}

fn resolve_external_occurrences(
    ir: &CadIr,
    source_path: &Path,
    visited_definitions: &mut HashSet<String>,
    hierarchy: &mut Vec<String>,
    hierarchy_keys: &mut Vec<String>,
    active_paths: &mut HashSet<PathBuf>,
    cache: &mut HashMap<(PathBuf, Option<String>), ImportOutput>,
    output: &mut Vec<ImportedModel>,
    diagnostics: &mut Vec<String>,
) -> Result<(), String> {
    let definitions = &ir.model.product_definitions;
    let occurrences = &ir.model.occurrences;
    let definition_by_id: HashMap<&str, &ProductDefinition> =
        definitions.iter().map(|definition| (definition.id.as_str(), definition)).collect();
    let occurrence_by_id: HashMap<&str, &Occurrence> =
        occurrences.iter().map(|occurrence| (occurrence.id.as_str(), occurrence)).collect();

    hierarchy.push(
        source_path.file_name().and_then(|name| name.to_str()).unwrap_or("CAD 文档").to_string()
    );
    hierarchy_keys.push("cadmpeg-document".into());
    for root in definitions.iter().filter(|definition| definition.is_root()) {
        walk_external_occurrences(
            ir, source_path, root, Transform::identity(),
            visited_definitions, hierarchy, hierarchy_keys,
            &definition_by_id, &occurrence_by_id, active_paths, cache, output, diagnostics,
        )?;
    }
    hierarchy.pop();
    hierarchy_keys.pop();
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn walk_external_occurrences(
    ir: &CadIr,
    source_path: &Path,
    definition: &ProductDefinition,
    parent_transform: Transform,
    visited_definitions: &mut HashSet<String>,
    hierarchy: &mut Vec<String>,
    hierarchy_keys: &mut Vec<String>,
    definition_by_id: &HashMap<&str, &ProductDefinition>,
    occurrence_by_id: &HashMap<&str, &Occurrence>,
    active_paths: &mut HashSet<PathBuf>,
    cache: &mut HashMap<(PathBuf, Option<String>), ImportOutput>,
    output: &mut Vec<ImportedModel>,
    diagnostics: &mut Vec<String>,
) -> Result<(), String> {
    let definition_key = definition.id.as_str().to_string();
    if !visited_definitions.insert(definition_key.clone()) {
        return Err(format!("CAD 装配定义存在循环引用：{definition_key}"));
    }

    for occurrence_id in &definition.occurrences {
        let Some(occurrence) = occurrence_by_id.get(occurrence_id.as_str()).copied() else {
            diagnostics.push(format!(
                "装配定义 {} 引用了不存在的 occurrence {}；该节点未能导入",
                definition.id.as_str(),
                occurrence_id.as_str(),
            ));
            continue;
        };
        if occurrence.suppressed == Some(true) || occurrence.visible == Some(false) {
            continue;
        }
        let Some(child) = definition_by_id.get(occurrence.prototype.as_str()).copied() else {
            diagnostics.push(format!(
                "装配实例 {} 的 prototype {} 不存在；该实例几何未能导入",
                occurrence.id.as_str(),
                occurrence.prototype.as_str(),
            ));
            continue;
        };
        let occurrence_transform = occurrence.transform.unwrap_or_else(Transform::identity);
        let composed = parent_transform.compose(occurrence_transform)
            .map_err(|error| format!("外部零件实例变换合成失败：{error}"))?;
        let name = occurrence.name.clone()
            .or_else(|| child.label.clone())
            .or_else(|| child.source_name.clone())
            .or_else(|| child.title.clone())
            .unwrap_or_else(|| child.id.as_str().to_string());
        hierarchy.push(name);
        hierarchy_keys.push(format!("occurrence:{}", occurrence.id.as_str()));

        match &child.storage {
            Storage::External(document) => {
                let reference = document.path.as_ref().ok_or_else(|| {
                    format!("外部 CAD 零件 {} 没有可用路径", child.id.as_str())
                })?;
                let resolved_path = resolve_external_path(source_path, reference.as_str())
                    .map_err(|error| format!("解析外部组件引用 {} 失败：{error}", reference.as_str()))?;
                let mut child_import = import_recursive(&resolved_path, document.object.as_deref(), active_paths, cache)
                    .map_err(|error| format!("解析外部组件 {} 失败：{error}", resolved_path.display()))?;
                diagnostics.extend(child_import.diagnostics.iter().cloned());
                for model in &mut child_import.models {
                    place_imported_model(model, composed);
                    let mut full_hierarchy = hierarchy.clone();
                    full_hierarchy.extend(model.hierarchy.iter().skip(1).cloned());
                    model.hierarchy = full_hierarchy;
                    let mut full_keys = hierarchy_keys.clone();
                    full_keys.extend(model.hierarchy_keys.iter().skip(1).cloned());
                    model.hierarchy_keys = full_keys;
                }
                output.extend(child_import.models);
            }
            _ => {
                walk_external_occurrences(
                    ir, source_path, child, composed, visited_definitions,
                    hierarchy, hierarchy_keys, definition_by_id, occurrence_by_id,
                    active_paths, cache, output, diagnostics,
                )?;
            }
        }

        hierarchy.pop();
        hierarchy_keys.pop();
    }
    visited_definitions.remove(&definition_key);
    Ok(())
}

/// Resolve a CAD external-document reference without silently substituting a
/// different file. Some assemblies retain an absolute path from the machine on
/// which they were authored; when that path is stale, a same-directory file
/// with the exact referenced filename is a safe, deterministic fallback.
fn resolve_external_path(source_path: &Path, reference: &str) -> Result<PathBuf, String> {
    let normalized = reference.replace('\\', "/");
    let referenced_path = PathBuf::from(&normalized);
    let source_dir = source_path.parent().unwrap_or_else(|| Path::new("."));
    let mut candidates = Vec::new();

    let is_absolute_reference = referenced_path.is_absolute()
        || normalized.starts_with("//")
        || normalized.as_bytes().get(1) == Some(&b':')
            && normalized.as_bytes().first().is_some_and(u8::is_ascii_alphabetic)
            && normalized.as_bytes().get(2) == Some(&b'/');

    if is_absolute_reference {
        candidates.push(referenced_path.clone());
        // A stale absolute path may safely fall back to an exact filename
        // beside the assembly. Do not do this for relative paths: their
        // subdirectory is meaningful, and a same-named sibling may be a
        // different component.
        if let Some(file_name) = referenced_path.file_name() {
            let sibling = source_dir.join(file_name);
            if !candidates.iter().any(|candidate| candidate == &sibling) {
                candidates.push(sibling);
            }
        }
    } else {
        candidates.push(source_dir.join(&referenced_path));
    }

    for candidate in &candidates {
        if candidate.is_file() {
            return Ok(candidate.clone());
        }
    }

    let checked = candidates.iter()
        .map(|candidate| candidate.display().to_string())
        .collect::<Vec<_>>()
        .join("；");
    Err(format!("找不到外部 CAD 文件“{reference}”；已检查：{checked}"))
}

fn place_imported_model(model: &mut ImportedModel, transform: Transform) {
    let rows = transform.affine_rows();
    let orientation = transform.orientation().unwrap_or(1.0);
    for point in &mut model.mesh.vertices {
        let placed = transform_point(rows, [point.x, point.y, point.z]);
        *point = DVec3::new(placed[0], placed[1], placed[2]);
    }
    for normal in &mut model.mesh.normals {
        let placed = transform_normal(transform, [normal.x, normal.y, normal.z]);
        *normal = DVec3::new(placed[0], placed[1], placed[2]);
    }
    for point in &mut model.mesh.edges {
        if !point.is_nan() {
            let placed = transform_point(rows, [point.x, point.y, point.z]);
            *point = DVec3::new(placed[0], placed[1], placed[2]);
        }
    }
    if orientation < 0.0 {
        for triangle in model.mesh.indices.chunks_exact_mut(3) {
            triangle.swap(0, 2);
        }
    }
    let (min, max) = model.mesh.vertices.iter().fold(
        (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
        |(min, max), point| (min.min(*point), max.max(*point)),
    );
    model.bounds = [min, max];
}

fn convert_document(ir: &CadIr, document_name: &str) -> Result<Vec<ImportedModel>, String> {
    let mut tessellator = Tessellator::new(ir, TESSELLATION_OPTIONS);
    let mut output = Vec::new();
    let mut stack = HashSet::<String>::new();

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
                &mut stack, &mut Vec::new(), &mut output,
            )?;
        }
    } else {
        // Some part decoders state bodies without a product-definition root.
        for body in &ir.geometry.bodies {
            emit_body(ir, &mut tessellator, body, Transform::identity(),
                vec![document_name.to_string(), body_display_name(body)],
                vec!["cadmpeg-document".into(), format!("body:{}", body.id.as_str())],
                &[], &mut output)?;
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
                vec!["cadmpeg-document".into(), key], &[], &mut output)?;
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
    occurrence_path: &mut Vec<String>,
    output: &mut Vec<ImportedModel>,
) -> Result<(), String> {
    let definition_key = definition.id.as_str().to_string();
    if !stack.insert(definition_key.clone()) {
        return Err(format!("cadmpeg 装配结构存在循环引用：{definition_key}"));
    }

    for body_id in &definition.bodies {
        if let Some(body) = ir.geometry.bodies.iter().find(|body| body.id == *body_id) {
            let name = body_display_name(body);
            hierarchy.push(name);
            hierarchy_keys.push(format!("body:{}", body.id.as_str()));
            emit_body(ir, tessellator, body, parent_transform, hierarchy.clone(), hierarchy_keys.clone(), occurrence_path, output)?;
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
        occurrence_path.push(occurrence.id.as_str().to_string());
        walk_definition(
            ir, tessellator, child, composed, hierarchy, hierarchy_keys,
            definition_by_id, occurrence_by_id, stack, occurrence_path, output,
        )?;
        occurrence_path.pop();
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
    occurrence_path: &[String],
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
    // Explicit body/face appearance bindings override the fallback colors
    // carried directly by the topology records. Instance-scoped bindings are
    // handled separately once the complete occurrence path is available.
    let body_color = appearance_color(ir, &AppearanceTarget::Body(body.id.clone()), occurrence_path)
        .or(body.color);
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
        // Face appearance wins over body appearance, which in turn wins
        // over the topology's own body color.
        let face_color = appearance_color(ir, &AppearanceTarget::Face(face.id.clone()), occurrence_path)
            .or(face.color)
            .or(body_color);
        if let Some(color) = face_color.map(ir_color_to_cadrum) {
            mesh.colormap.insert(face_id, color);
        }
        for point in &face_mesh.positions {
            let p = transform_point(rows, [point.x, point.y, point.z]);
            mesh.vertices.push(DVec3::new(p[0], p[1], p[2]));
        }
        for normal in &face_mesh.normals {
            let n = transform_normal(body_transform, [normal.x, normal.y, normal.z]);
            mesh.normals.push(DVec3::new(n[0], n[1], n[2]));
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

/// Resolve a body/face appearance binding to its diffuse color. Exact
/// occurrence paths are matched before definition-wide bindings so a material
/// override on one repeated instance cannot leak onto its siblings. Paths
/// that select a non-default configuration are left to a configuration-aware
/// importer rather than being applied to the wrong active state.
fn appearance_color(
    ir: &CadIr,
    target: &AppearanceTarget,
    occurrence_path: &[String],
) -> Option<IrColor> {
    let path_matches = |binding: &cadmpeg_ir::appearance::AppearanceBinding| {
        instance_path_matches(binding.target.path.as_ref(), occurrence_path)
    };
    let color_for = |binding: &cadmpeg_ir::appearance::AppearanceBinding| {
        ir.model.appearances.iter()
            .find(|appearance| appearance.id == binding.appearance)
            .and_then(|appearance| appearance.base_color)
    };
    // An exact instance path takes precedence over a definition-wide binding.
    ir.model.appearance_bindings.iter()
        .filter(|binding| &binding.target.entity == target && binding.target.path.is_some() && path_matches(binding))
        .filter_map(color_for)
        .last()
        .or_else(|| {
            ir.model.appearance_bindings.iter()
                .filter(|binding| &binding.target.entity == target && binding.target.path.is_none())
                .filter_map(color_for)
                .last()
        })
}

/// Match an appearance binding's complete instance path. A definition-wide
/// binding has no path; an instance binding must match every occurrence step.
/// Configuration-qualified and native-only paths are intentionally excluded
/// until the importer can select those configurations explicitly.
fn instance_path_matches(path: Option<&OccurrencePath>, occurrence_path: &[String]) -> bool {
    let Some(path) = path else {
        return true;
    };
    path.0.len() == occurrence_path.len()
        && path.0.iter().zip(occurrence_path).all(|(step, id)| {
            step.configuration.is_none()
                && matches!(&step.occurrence, StepRef::Occurrence(occurrence) if occurrence.as_str() == id)
        })
}

fn transform_point(rows: [[f64; 4]; 3], point: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|row| {
        rows[row][0] * point[0] + rows[row][1] * point[1] + rows[row][2] * point[2] + rows[row][3]
    })
}

fn transform_normal(transform: Transform, normal: [f64; 3]) -> [f64; 3] {
    transform.apply_normal(Vector3::new(normal[0], normal[1], normal[2]))
        .map(|unit| {
            let value = unit.as_raw();
            [value.x, value.y, value.z]
        })
        .unwrap_or([0.0; 3])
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
    fn external_reference_falls_back_to_same_directory_filename() {
        use std::sync::atomic::{AtomicUsize, Ordering};
        static NEXT: AtomicUsize = AtomicUsize::new(0);

        let root = std::env::temp_dir().join(format!(
            "mycad-cadmpeg-reference-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed),
        ));
        std::fs::create_dir_all(&root).unwrap();
        let assembly = root.join("assembly.sldasm");
        let part = root.join("part.sldprt");
        std::fs::write(&assembly, b"").unwrap();
        std::fs::write(&part, b"").unwrap();

        let resolved = resolve_external_path(&assembly, r"C:\old-machine\project\part.sldprt")
            .unwrap();
        assert_eq!(resolved, part);

        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn external_reference_prefers_existing_relative_subdirectory() {
        use std::sync::atomic::{AtomicUsize, Ordering};
        static NEXT: AtomicUsize = AtomicUsize::new(0);

        let root = std::env::temp_dir().join(format!(
            "mycad-cadmpeg-relative-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed),
        ));
        std::fs::create_dir_all(root.join("components")).unwrap();
        let assembly = root.join("assembly.iam");
        let part = root.join("components").join("part.ipt");
        std::fs::write(&assembly, b"").unwrap();
        std::fs::write(&part, b"").unwrap();

        let resolved = resolve_external_path(&assembly, "components/part.ipt").unwrap();
        assert_eq!(resolved, part);

        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn missing_relative_subdirectory_does_not_fall_back_to_same_named_sibling() {
        use std::sync::atomic::{AtomicUsize, Ordering};
        static NEXT: AtomicUsize = AtomicUsize::new(0);

        let root = std::env::temp_dir().join(format!(
            "mycad-cadmpeg-no-relative-fallback-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed),
        ));
        std::fs::create_dir_all(&root).unwrap();
        let assembly = root.join("assembly.iam");
        let sibling = root.join("part.ipt");
        std::fs::write(&assembly, b"").unwrap();
        std::fs::write(&sibling, b"").unwrap();

        let error = resolve_external_path(&assembly, "components/part.ipt").unwrap_err();
        assert!(error.contains("components"));
        assert!(!error.contains(&sibling.display().to_string()));

        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn appearance_instance_paths_match_only_the_exact_default_instance() {
        use cadmpeg_ir::{
            design::selection::{OccurrencePath, PathStep, StepRef},
            ids::OccurrenceId,
        };

        let occurrence = |id: &str| OccurrenceId::try_from(id.to_owned()).unwrap();
        let path = OccurrencePath(vec![
            PathStep {
                occurrence: StepRef::Occurrence(occurrence("test:occurrence#outer")),
                configuration: None,
            },
            PathStep {
                occurrence: StepRef::Occurrence(occurrence("test:occurrence#inner")),
                configuration: None,
            },
        ]);
        let exact = vec!["test:occurrence#outer".into(), "test:occurrence#inner".into()];
        let sibling = vec!["test:occurrence#outer".into(), "test:occurrence#other".into()];
        let shortened = vec!["test:occurrence#outer".into()];

        assert!(instance_path_matches(Some(&path), &exact));
        assert!(!instance_path_matches(Some(&path), &sibling));
        assert!(!instance_path_matches(Some(&path), &shortened));
        assert!(instance_path_matches(None, &sibling));
    }

    #[test]
    fn affine_normal_transform_uses_inverse_transpose() {
        let transform = Transform::affine([
            [2.0, 0.0, 0.0, 0.0],
            [0.0, 3.0, 0.0, 0.0],
            [0.0, 0.0, 4.0, 0.0],
        ]).unwrap();
        let normal = transform_normal(transform, [1.0, 1.0, 0.0]);
        let expected_length = (0.25_f64 + 1.0 / 9.0).sqrt();
        assert!((normal[0] - 0.5 / expected_length).abs() < 1.0e-12);
        assert!((normal[1] - (1.0 / 3.0) / expected_length).abs() < 1.0e-12);
        assert!(normal[2].abs() < 1.0e-12);
    }

    #[test]
    fn repeated_external_instances_keep_independent_world_placements() {
        let base = ImportedModel {
            hierarchy: vec!["part.sldprt".into(), "Body".into()],
            hierarchy_keys: vec!["cadmpeg-document".into(), "body:1".into()],
            name: "Body".into(),
            bounds: [DVec3::new(1.0, 2.0, 3.0); 2],
            mesh: Mesh {
                vertices: vec![DVec3::new(1.0, 2.0, 3.0)],
                normals: vec![DVec3::Z],
                indices: vec![0, 0, 0],
                face_ids: vec![7],
                colormap: HashMap::new(),
                edges: vec![DVec3::NAN, DVec3::ZERO, DVec3::X],
            },
        };
        let mut first = base.clone();
        let mut second = base;
        let first_transform = Transform::affine([
            [1.0, 0.0, 0.0, 10.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
        ]).unwrap();
        let second_transform = Transform::affine([
            [1.0, 0.0, 0.0, -10.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
        ]).unwrap();

        place_imported_model(&mut first, first_transform);
        place_imported_model(&mut second, second_transform);

        assert_eq!(first.mesh.vertices[0], DVec3::new(11.0, 2.0, 3.0));
        assert_eq!(second.mesh.vertices[0], DVec3::new(-9.0, 2.0, 3.0));
        assert!(first.mesh.edges[0].is_nan());
        assert_eq!(first.bounds[0], first.mesh.vertices[0]);
        assert_eq!(second.bounds[1], second.mesh.vertices[0]);
        assert_eq!(first.mesh.normals[0], DVec3::Z);
    }

    #[test]
    fn reflected_external_instance_reverses_triangle_winding() {
        let mut model = ImportedModel {
            hierarchy: vec!["part.sldprt".into(), "Body".into()],
            hierarchy_keys: vec!["cadmpeg-document".into(), "body:1".into()],
            name: "Body".into(),
            bounds: [DVec3::ZERO; 2],
            mesh: Mesh {
                vertices: vec![DVec3::ZERO, DVec3::X, DVec3::Y],
                normals: vec![DVec3::Z; 3],
                indices: vec![0, 1, 2],
                face_ids: vec![7],
                colormap: HashMap::new(),
                edges: Vec::new(),
            },
        };
        let reflection = Transform::affine([
            [-1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
        ]).unwrap();
        place_imported_model(&mut model, reflection);
        assert_eq!(model.mesh.indices, vec![2, 1, 0]);
        assert_eq!(model.mesh.vertices[1], -DVec3::X);
        assert_eq!(model.mesh.normals[0], DVec3::Z);
    }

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
