use cadrum::{Color, DVec3, Mesh};
use mycad_import_types::ImportedModel;
use mycad_ir::{Diagnostic, DiagnosticSeverity, Document, SourceFormat};
use nwdc_rs::{
    hierarchy::Node,
    model::{self, Model, ModelOptions, Placement},
};
use std::{collections::HashMap, fs, path::Path};


/// Parse NWD/NWC through nwdc-rs's native Parser-to-IR adapter.
///
/// This is the first production format path that bypasses the legacy
/// ImportedModel flattening stage. The returned Document retains parser-side
/// hierarchy, shared geometry, placements, materials and source diagnostics.
pub fn import_document(path: &Path) -> Result<Document, String> {
    let bytes = fs::read(path).map_err(|error| format!("NWD/NWC 文件读取失败：{error}"))?;
    let extension = path.extension().and_then(|value| value.to_str())
        .unwrap_or("").to_ascii_lowercase();
    let format = match extension.as_str() {
        "nwd" => SourceFormat::Nwd,
        "nwc" => SourceFormat::Nwc,
        _ => return Err(format!("NWD 导入器不支持扩展名：.{extension}")),
    };
    let file_name = path.file_name().and_then(|value| value.to_str())
        .unwrap_or("Navisworks 模型").to_string();
    let mut report = nwdc_rs::ir_bridge::read_into_ir(
        &bytes,
        &ModelOptions::default(),
        format,
        file_name,
    ).map_err(|error| format!("NWD/NWC Parser-to-IR 失败：{error}"))?;
    report.document.source.source_path = Some(path.to_string_lossy().into_owned());
    for (index, warning) in report.warnings.into_iter().enumerate() {
        if !warning.trim().is_empty() {
            report.document.diagnostics.push(Diagnostic {
                severity: DiagnosticSeverity::Warning,
                code: format!("nwd.parser_adapter.{index}"),
                message: warning,
                source_id: None,
            });
        }
    }
    report.document.validate()
        .map_err(|errors| format!("NWD/NWC 生成的 cad-IR Document 无效：{errors:#?}"))?;
    Ok(report.document)
}

pub fn import(path: &Path) -> Result<Vec<ImportedModel>, String> {
    import_with_diagnostics(path).map(|(models, _)| models)
}

pub fn import_with_diagnostics(path: &Path) -> Result<(Vec<ImportedModel>, Vec<String>), String> {
    let bytes = fs::read(path).map_err(|e| format!("NWD/NWC 文件读取失败：{e}"))?;
    let started = std::time::Instant::now();
    let options = ModelOptions::default();
    let model = model::read(&bytes, &options)
        .map_err(|e| format!("NWD/NWC 解析失败：{e}"))?;
    let document = path.file_name().and_then(|s| s.to_str()).unwrap_or("Navisworks 模型");
    let mut output = Vec::with_capacity(model.placements.len());
    let mut diagnostics = Vec::new();

    for placement in &model.placements {
        let Some(record) = model.records.get(placement.geometry_index) else {
            diagnostics.push(format!("片段 {} 引用无效几何记录 {}", placement.id, placement.geometry_index));
            continue;
        };
        if record.indices.len() < 3 || record.indices.len() % 3 != 0 {
            if record.primitive_count() > 0 {
                diagnostics.push(format!("片段 {} 是线、点或非三角面几何，当前视口导入器暂不显示该类图元", placement.id));
            }
            continue;
        }
        if record.indices.iter().any(|&i| i as usize >= record.vertices.len()) {
            diagnostics.push(format!("片段 {} 的三角索引越界，已跳过", placement.id));
            continue;
        }

        let vertices: Vec<DVec3> = record.vertices.iter()
            .map(|&v| {
                let p = nwdc_rs::export_obj::transform_point(placement, v);
                DVec3::new(p[0], p[1], p[2])
            })
            .collect();
        if vertices.iter().any(|v| !v.is_finite()) {
            diagnostics.push(format!("片段 {} 含非有限坐标，已跳过", placement.id));
            continue;
        }

        let mut normals = vec![DVec3::ZERO; vertices.len()];
        for tri in record.indices.chunks_exact(3) {
            let (a, b, c) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            let normal = (vertices[b] - vertices[a]).cross(vertices[c] - vertices[a]).normalize_or_zero();
            normals[a] += normal;
            normals[b] += normal;
            normals[c] += normal;
        }
        for normal in &mut normals {
            *normal = normal.normalize_or_zero();
        }

        let face_id = placement.id as u64;
        let color = placement.material
            .and_then(|i| model.materials.get(i))
            .map(|m| m.color)
            .unwrap_or([0.72, 0.75, 0.80, 1.0]);
        let mesh = Mesh {
            vertices: vertices.clone(),
            normals,
            indices: record.indices.iter().map(|&i| i as usize).collect(),
            face_ids: vec![face_id; record.indices.len() / 3],
            colormap: HashMap::from([(face_id, Color {
                r: color[0], g: color[1], b: color[2],
            })]),
            edges: Vec::new(),
        };
        let (min, max) = vertices.iter().fold(
            (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
            |(min, max), p| (min.min(*p), max.max(*p)),
        );
        let (hierarchy, hierarchy_keys, name) = hierarchy_for(&model, placement, document);
        output.push(ImportedModel {
            hierarchy,
            hierarchy_keys,
            name,
            bounds: [min, max],
            mesh,
        });
    }

    if output.is_empty() {
        return Err(format!(
            "NWD/NWC 已解析（{} 个几何记录、{} 个片段），但没有找到可显示的三角面网格。线、点和参数化图元需要后续单独接入。",
            model.records.len(), model.placements.len()
        ));
    }
    diagnostics.push(format!(
        "NWD/NWC 导入完成：{} 个网格，{} 个层级节点，{} 个材质，用时 {:.2}s",
        output.len(),
        model.hierarchy.as_ref().map(|h| h.nodes.len()).unwrap_or(0),
        model.materials.len(),
        started.elapsed().as_secs_f32()
    ));
    Ok((output, diagnostics))
}

fn hierarchy_for(model: &Model, placement: &Placement, document: &str) -> (Vec<String>, Vec<String>, String) {
    let Some(tree) = model.hierarchy.as_ref() else {
        return (
            vec![document.to_string()],
            vec!["nwd-document".to_string()],
            format!("构件 {}", placement.id + 1),
        );
    };
    let Some(mut index) = placement.node_seq else {
        return (
            vec![document.to_string()],
            vec!["nwd-document".to_string()],
            format!("构件 {}", placement.id + 1),
        );
    };
    let mut chain: Vec<&Node> = Vec::new();
    while let Some(node) = tree.nodes.get(index) {
        if node.tag == 0 { break; }
        chain.push(node);
        let Some(parent) = node.parent else { break };
        index = parent;
    }
    chain.reverse();
    let mut hierarchy = vec![document.to_string()];
    let mut keys = vec!["nwd-document".to_string()];
    for node in &chain {
        let label = if node.name.trim().is_empty() {
            format!("{} {}", node.internal, node.id)
        } else {
            node.name.clone()
        };
        hierarchy.push(label);
        keys.push(node.element_guid
            .map(|g| format!("nwd-guid:{g:032x}"))
            .unwrap_or_else(|| format!("nwd-node:{}:{}", node.stored, node.id)));
    }
    let name = chain.last()
        .map(|n| if n.name.is_empty() { format!("构件 {}", placement.id + 1) } else { n.name.clone() })
        .unwrap_or_else(|| format!("构件 {}", placement.id + 1));
    (hierarchy, keys, name)
}
