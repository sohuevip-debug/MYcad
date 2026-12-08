use cadrum::{Color, DVec3, Mesh};
use glam::Vec3;
use mycad_import_types::ImportedModel;
use mycad_ir::{Diagnostic, DiagnosticSeverity, Document};
use std::{collections::HashMap, path::Path};

use vue_rs::{
    parse_vue_file,
    store::{GeometryId, Node, NodeId, NodeKind, Store},
};

struct VueImporter<'a> {
    store: &'a Store,
    models: Vec<ImportedModel>,
    face_id: u64,
    error: Option<String>,
}

impl<'a> VueImporter<'a> {
    fn new(store: &'a Store) -> Self {
        Self { store, models: Vec::new(), face_id: 0, error: None }
    }

    fn visit(&mut self, id: NodeId, hierarchy: &mut Vec<String>, keys: &mut Vec<String>) {
        let Some(node) = self.store.get_node(id).cloned() else { return };
        let label = node_label(self.store, &node);
        if !label.is_empty() {
            hierarchy.push(label.clone());
            keys.push(format!("vue-node:{}", id.0));
        }

        if let NodeKind::SubGroup(group) = &node.kind {
            if let Some(first) = group.first_geometry {
                for raw in first.0..first.0.saturating_add(group.geometry_count as u32) {
                    self.push_geometry(GeometryId(raw), hierarchy, keys);
                    if self.error.is_some() { break; }
                }
            }
        } else if let NodeKind::Object(object) = &node.kind {
            if let Some(first) = object.first_geometry {
                self.push_geometry(first, hierarchy, keys);
            }
        }

        let mut child = node.first_child;
        while let Some(child_id) = child {
            self.visit(child_id, hierarchy, keys);
            child = self.store.get_node(child_id).and_then(|n| n.next);
            if self.error.is_some() { break; }
        }

        if !label.is_empty() {
            hierarchy.pop();
            keys.pop();
        }
    }

    fn push_geometry(&mut self, id: GeometryId, hierarchy: &[String], keys: &[String]) {
        let Some(geometry) = self.store.get_geometry(id) else {
            self.error = Some(format!("VUE 几何索引无效：{}", id.0));
            return;
        };
        if geometry.vertices.is_empty() || geometry.indices.len() < 3 || geometry.indices.len() % 3 != 0 {
            return;
        }
        if geometry.indices.iter().any(|&i| i as usize >= geometry.vertices.len()) {
            self.error = Some(format!("VUE 几何索引越界：{}", id.0));
            return;
        }

        let mut min = DVec3::splat(f64::INFINITY);
        let mut max = DVec3::splat(f64::NEG_INFINITY);
        let vertices: Vec<DVec3> = geometry.vertices.iter().map(|v| {
            let p = geometry.transform.transform_point3(*v);
            let p = DVec3::new(p.x as f64, p.y as f64, p.z as f64);
            min = min.min(p);
            max = max.max(p);
            p
        }).collect();
        if vertices.iter().any(|p| !p.is_finite()) {
            self.error = Some(format!("VUE 几何包含非有限坐标：{}", id.0));
            return;
        }

        let mut normals = vec![Vec3::ZERO; vertices.len()];
        for tri in geometry.indices.chunks_exact(3) {
            let (a, b, c) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            let pa = geometry.vertices[a];
            let pb = geometry.vertices[b];
            let pc = geometry.vertices[c];
            let n = (pb - pa).cross(pc - pa).normalize_or_zero();
            normals[a] += n;
            normals[b] += n;
            normals[c] += n;
        }
        let normal_matrix = geometry.transform.matrix3.inverse().transpose();
        let normals: Vec<DVec3> = normals.into_iter().map(|n| {
            let n = (normal_matrix * n).normalize_or_zero();
            DVec3::new(n.x as f64, n.y as f64, n.z as f64)
        }).collect();

        let face_id = self.face_id;
        self.face_id = self.face_id.saturating_add(1);
        let color = geometry.color;
        let mesh = Mesh {
            vertices,
            normals,
            indices: geometry.indices.iter().map(|&i| i as usize).collect(),
            face_ids: vec![face_id; geometry.indices.len() / 3],
            colormap: HashMap::from([(face_id, Color {
                r: ((color >> 16) & 0xff) as f32 / 255.0,
                g: ((color >> 8) & 0xff) as f32 / 255.0,
                b: (color & 0xff) as f32 / 255.0,
            })]),
            edges: Vec::new(),
        };
        self.models.push(ImportedModel {
            hierarchy: hierarchy.to_vec(),
            hierarchy_keys: keys.to_vec(),
            name: format!("{} {}", geometry.kind.label(), id.0 + 1),
            bounds: [min, max],
            mesh,
        });
    }
}

fn node_label(store: &Store, node: &Node) -> String {
    match &node.kind {
        NodeKind::File(file) => {
            let path = store.get_string(file.path);
            if path.is_empty() { "VUE 文档".into() } else {
                Path::new(path).file_name().and_then(|s| s.to_str()).unwrap_or(path).to_string()
            }
        }
        NodeKind::Model(model) => store.get_string(model.name).to_string(),
        NodeKind::Object(object) => {
            let name = store.get_string(object.name);
            let kind = store.get_string(object.type_name);
            match (kind.is_empty(), name.is_empty()) {
                (false, false) => format!("{kind}: {name}"),
                (false, true) => kind.to_string(),
                (true, false) => name.to_string(),
                (true, true) => "Object".into(),
            }
        }
        NodeKind::Aspect(aspect) => store.get_string(aspect.name).to_string(),
        NodeKind::SubGroup(group) => store.get_string(group.name).to_string(),
    }
}


/// Parse VUE and its supported ATT sidecar through vue-rs's native Parser-to-IR
/// adapter. This bypasses the transitional ImportedModel/world-space flattening.
pub fn import_document(path: &Path) -> Result<Document, String> {
    let mut report = vue_rs::ir_bridge::read_file_into_ir(
        path,
        vue_rs::parser::VueParseOptions::default(),
    ).map_err(|error| format!("VUE Parser-to-IR 失败：{error}"))?;
    for (index, warning) in report.warnings.into_iter().enumerate() {
        if !warning.trim().is_empty() {
            report.document.diagnostics.push(Diagnostic {
                severity: DiagnosticSeverity::Warning,
                code: format!("vue.parser_adapter.{index}"),
                message: warning,
                source_id: None,
            });
        }
    }
    report.document.validate()
        .map_err(|errors| format!("VUE 生成的 cad-IR Document 无效：{errors:#?}"))?;
    Ok(report.document)
}

pub fn import(path: &Path) -> Result<Vec<ImportedModel>, String> {
    import_with_diagnostics(path).map(|(models, _)| models)
}

pub fn import_with_diagnostics(path: &Path) -> Result<(Vec<ImportedModel>, Vec<String>), String> {
    let (store, report) = parse_vue_file(path)
        .map_err(|error| format!("VUE 解析失败：{error}"))?;
    let mut importer = VueImporter::new(&store);
    let mut hierarchy = Vec::new();
    let mut keys = Vec::new();
    for root in store.roots() {
        importer.visit(*root, &mut hierarchy, &mut keys);
        if importer.error.is_some() { break; }
    }
    if let Some(error) = importer.error { return Err(error); }
    if importer.models.is_empty() {
        return Err("VUE 文件解析完成，但没有可显示的三角网格".into());
    }
    let mut diagnostics = report.diagnostics;
    diagnostics.extend(store.diagnostics.iter().cloned());
    Ok((importer.models, diagnostics))
}
