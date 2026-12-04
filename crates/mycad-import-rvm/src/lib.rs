use std::collections::HashMap;
use std::path::PathBuf;
use cadrum::{DVec3, Mesh};
use mycad_import_types::ImportedModel;

struct ObjModelBuilder {
    name: String,
    vertices: Vec<DVec3>,
    normals: Vec<DVec3>,
    indices: Vec<usize>,
    face_ids: Vec<u64>,
    colormap: HashMap<u64, cadrum::Color>,
}

impl ObjModelBuilder {
    fn new(name: String) -> Self {
        Self {
            name,
            vertices: Vec::new(),
            normals: Vec::new(),
            indices: Vec::new(),
            face_ids: Vec::new(),
            colormap: HashMap::new(),
        }
    }

    fn finish(self) -> Option<ImportedModel> {
        if self.indices.is_empty() {
            return None;
        }
        let mut min = DVec3::splat(f64::INFINITY);
        let mut max = DVec3::splat(f64::NEG_INFINITY);
        for point in &self.vertices {
            min = min.min(*point);
            max = max.max(*point);
        }
        Some(ImportedModel {
            name: self.name,
            bounds: [min, max],
            mesh: Mesh {
                vertices: self.vertices,
                normals: self.normals,
                indices: self.indices,
                face_ids: self.face_ids,
                colormap: self.colormap,
                edges: Vec::new(),
            },
        })
    }
}

fn parse_obj_models(path: &std::path::Path) -> Result<Vec<ImportedModel>, String> {
    let source = std::fs::read_to_string(path)
        .map_err(|error| format!("RVM 临时 OBJ 读取失败：{error}"))?;
    let mut positions: Vec<DVec3> = Vec::new();
    let mut source_normals: Vec<DVec3> = Vec::new();
    let mut material_colors: HashMap<String, cadrum::Color> = HashMap::new();
    let mut output = Vec::new();
    let mut builder = ObjModelBuilder::new(path.file_stem().and_then(|v| v.to_str()).unwrap_or("RVM").to_string());
    let mut current_material = String::new();
    let mut next_face_id = 0u64;

    let resolve_index = |raw: &str, count: usize| -> Option<usize> {
        let value = raw.parse::<i64>().ok()?;
        let index = if value > 0 { value - 1 } else { count as i64 + value };
        (index >= 0 && (index as usize) < count).then_some(index as usize)
    };

    for (line_number, line) in source.lines().enumerate() {
        let mut fields = line.split_whitespace();
        let Some(kind) = fields.next() else { continue };
        match kind {
            "v" => {
                let values: Vec<f64> = fields.take(3).filter_map(|v| v.parse().ok()).collect();
                if values.len() != 3 || values.iter().any(|v| !v.is_finite()) {
                    return Err(format!("OBJ 第 {} 行顶点格式无效", line_number + 1));
                }
                positions.push(DVec3::new(values[0], values[1], values[2]));
            }
            "vn" => {
                let values: Vec<f64> = fields.take(3).filter_map(|v| v.parse().ok()).collect();
                if values.len() == 3 {
                    source_normals.push(DVec3::new(values[0], values[1], values[2]).normalize_or_zero());
                }
            }
            "mtllib" => {
                if let Some(name) = fields.next() {
                    let mtl_path = path.parent().unwrap_or_else(|| std::path::Path::new(".")).join(name);
                    if let Ok(mtl) = std::fs::read_to_string(mtl_path) {
                        let mut material = String::new();
                        for mtl_line in mtl.lines() {
                            let mut parts = mtl_line.split_whitespace();
                            match parts.next() {
                                Some("newmtl") => material = parts.next().unwrap_or("").to_string(),
                                Some("Kd") => {
                                    let rgb: Vec<f32> = parts.take(3).filter_map(|v| v.parse().ok()).collect();
                                    if rgb.len() == 3 {
                                        material_colors.insert(material.clone(), cadrum::Color {
                                            r: rgb[0].clamp(0.0, 1.0),
                                            g: rgb[1].clamp(0.0, 1.0),
                                            b: rgb[2].clamp(0.0, 1.0),
                                        });
                                    }
                                }
                                _ => {}
                            }
                        }
                    }
                }
            }
            "o" | "g" => {
                let name = fields.collect::<Vec<_>>().join(" ");
                if !builder.indices.is_empty() {
                    if let Some(model) = std::mem::replace(&mut builder, ObjModelBuilder::new(name.clone())).finish() {
                        output.push(model);
                    }
                } else if !name.is_empty() {
                    builder.name = name;
                }
            }
            "usemtl" => current_material = fields.next().unwrap_or("").to_string(),
            "f" => {
                let corners: Vec<(usize, Option<usize>)> = fields.map(|token| {
                    let mut parts = token.split('/');
                    let vertex = parts.next().and_then(|v| resolve_index(v, positions.len()))
                        .ok_or_else(|| format!("OBJ 第 {} 行面索引无效", line_number + 1))?;
                    let _texture = parts.next();
                    let normal = parts.next().and_then(|v| if v.is_empty() { None } else { resolve_index(v, source_normals.len()) });
                    Ok((vertex, normal))
                }).collect::<Result<_, String>>()?;
                if corners.len() < 3 { continue; }
                for corner in 1..(corners.len() - 1) {
                    let triangle = [corners[0], corners[corner], corners[corner + 1]];
                    let p = triangle.map(|(index, _)| positions[index]);
                    let geometric_normal = (p[1] - p[0]).cross(p[2] - p[0]).normalize_or_zero();
                    let face_id = next_face_id;
                    next_face_id += 1;
                    for (vertex_index, normal_index) in triangle {
                        builder.vertices.push(positions[vertex_index]);
                        let normal = normal_index.map(|index| source_normals[index]).filter(|n| n.length_squared() > 1.0e-12).unwrap_or(geometric_normal);
                        builder.normals.push(normal);
                        let vertex_index = builder.indices.len();
                        builder.indices.push(vertex_index);
                    }
                    builder.face_ids.push(face_id);
                    let color = material_colors.get(&current_material).copied().unwrap_or(cadrum::Color {
                        r: 0.72, g: 0.76, b: 0.82,
                    });
                    builder.colormap.insert(face_id, color);
                }
            }
            _ => {}
        }
    }
    if let Some(model) = builder.finish() { output.push(model); }
    if output.is_empty() {
        return Err("RVM 已转换，但 OBJ 中没有可显示的三角面；请检查 RVM 内容或解析器支持情况".into());
    }
    Ok(output)
}

fn rvmparser_executable() -> Result<PathBuf, String> {
    let executable_dir = std::env::current_exe().ok().and_then(|p| p.parent().map(PathBuf::from));
    let mut candidates = Vec::new();
    if let Some(dir) = executable_dir {
        candidates.push(dir.join("workers").join("rvm").join("rvmparser.exe"));
        if let Some(parent) = dir.parent() {
            candidates.push(parent.join("mycad").join("workers").join("rvm").join("rvmparser.exe"));
        }
    }
    if let Ok(dir) = std::env::current_dir() {
        candidates.push(dir.join("mycad").join("workers").join("rvm").join("rvmparser.exe"));
        candidates.push(dir.join("workers").join("rvm").join("rvmparser.exe"));
    }
    candidates.into_iter().find(|path| path.is_file())
        .ok_or_else(|| "找不到原生 RVM 解析器 workers/rvm/rvmparser.exe".to_string())
}

pub fn import(path: &std::path::Path) -> Result<Vec<ImportedModel>, String> {
    let parser = rvmparser_executable()?;
    let unique = format!("MYcad-rvm-{}-{}", std::process::id(), std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH).unwrap_or_default().as_nanos());
    let directory = std::env::temp_dir().join(unique);
    std::fs::create_dir_all(&directory).map_err(|error| format!("创建 RVM 临时目录失败：{error}"))?;
    let glb_path = directory.join("model.glb");
    let result = (|| {
        let output = std::process::Command::new(&parser)
            .arg(format!("--output-gltf={}", glb_path.display()))
            .arg("--output-gltf-attributes=true")
            .arg("--output-gltf-rotate-z-to-y=false")
            .arg("--output-gltf-merge-geos=false")
            .arg("--tolerance=0.1")
            .arg(path)
            .output()
            .map_err(|error| format!("启动原生 RVM 解析器失败：{error}"))?;
        if !output.status.success() {
            let stderr = String::from_utf8_lossy(&output.stderr);
            let stdout = String::from_utf8_lossy(&output.stdout);
            return Err(format!("RVM 解析失败（退出码 {:?}）：{} {}", output.status.code(), stderr.trim(), stdout.trim()));
        }
        let glb = std::fs::read(&glb_path)
            .map_err(|error| format!("RVM GLB 输出读取失败：{error}"))?;
        mycad_import_rvt::parse_gltf_models(&glb)
    })();
    let _ = std::fs::remove_dir_all(&directory);
    result
}
