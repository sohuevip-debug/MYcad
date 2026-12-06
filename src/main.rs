#![cfg_attr(target_os = "windows", windows_subsystem = "windows")]
use cadrum::{DVec3, Mesh, Solid};
use eframe::egui::{self, Color32, PaintCallbackInfo, Pos2, Rect, Sense, Vec2};
use egui_wgpu::{Callback, CallbackResources, CallbackTrait};
use std::f64::consts::{FRAC_PI_2, PI};
use std::fs::File;
use std::io::Cursor;
use std::path::PathBuf;
use std::sync::{mpsc, Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};
use mycad_import_types::ImportedModel;
use mycad_ship_weld::{detect_candidates, DetectionOptions, JointCandidate, MemberId, MemberKind, MemberRef};


fn source_document_for_model(model: &ModelItem, current_file: Option<&PathBuf>) -> String {
    model.hierarchy.first().filter(|name| !name.trim().is_empty()).cloned()
        .or_else(|| current_file.and_then(|path| path.file_name())
            .map(|name| name.to_string_lossy().into_owned()))
        .unwrap_or_else(|| "unspecified-document".into())
}


/// Infer only broad member categories from source component names.
/// Ambiguous names remain Other; this is a hint for review, not authoritative metadata.
fn member_kind_from_name(name: &str) -> MemberKind {
    let n = name.to_lowercase();
    if ["girder", "longitudinal girder", "纵桁", "桁材"].iter().any(|k| n.contains(k)) {
        return MemberKind::Girder;
    }
    if ["stiffener", "longitudinal", "stringer", "rib", "加强筋", "纵骨", "骨材"].iter().any(|k| n.contains(k)) {
        return MemberKind::Stiffener;
    }
    if ["frame", "肋骨", "肋框", "横框"].iter().any(|k| n.contains(k)) {
        return MemberKind::Frame;
    }
    if ["bracket", "kneepad", "肘板", "支架"].iter().any(|k| n.contains(k)) {
        return MemberKind::Bracket;
    }
    if ["profile", "t-bar", "angle bar", "bulb", "型材", "球扁钢"].iter().any(|k| n.contains(k)) {
        return MemberKind::Profile;
    }
    if ["pipe", "管"].iter().any(|k| n.contains(k)) {
        return MemberKind::Pipe;
    }
    if ["plate", "deck", "bulkhead", "shell", "hull", "甲板", "舱壁", "外板", "底板", "板"].iter().any(|k| n.contains(k)) {
        return MemberKind::Plate;
    }
    MemberKind::Other("Unclassified".into())
}


/// Stable member key must match detect_weld_candidates() exactly.
fn member_id_for_model(model: &ModelItem, index: usize, current_file: Option<&PathBuf>) -> String {
    let document = source_document_for_model(model, current_file);
    let node_key = if model.hierarchy_keys.is_empty() {
        format!("{document}/unkeyed-primitive:{index}:{}", model.name)
    } else {
        format!("{document}/{}", model.hierarchy_keys.join("/"))
    };
    let mut hash = 0xcbf29ce484222325_u64;
    for byte in node_key.bytes() {
        hash ^= byte as u64;
        hash = hash.wrapping_mul(0x100000001b3);
    }
    format!("member-{hash:016x}")
}

fn point_segment_distance(point: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    let ab = [b[0]-a[0], b[1]-a[1], b[2]-a[2]];
    let ap = [point[0]-a[0], point[1]-a[1], point[2]-a[2]];
    let denom = ab.iter().map(|v| v*v).sum::<f64>();
    let t = if denom <= 1.0e-18 { 0.0 } else {
        (ap.iter().zip(ab.iter()).map(|(x,y)| x*y).sum::<f64>() / denom).clamp(0.0, 1.0)
    };
    ((point[0]-(a[0]+ab[0]*t)).powi(2)
        +(point[1]-(a[1]+ab[1]*t)).powi(2)
        +(point[2]-(a[2]+ab[2]*t)).powi(2)).sqrt()
}

fn point_polyline_distance(point: [f64; 3], path: &[[f64; 3]]) -> f64 {
    path.windows(2).map(|pair| point_segment_distance(point, pair[0], pair[1]))
        .fold(f64::INFINITY, f64::min)
}

fn weld_path_matches(a: &[[f64; 3]], b: &[[f64; 3]]) -> bool {
    if a.len() < 2 || b.len() < 2 { return false; }
    let length = |points: &[[f64; 3]]| points.windows(2).map(|p| {
        ((p[1][0]-p[0][0]).powi(2)+(p[1][1]-p[0][1]).powi(2)+(p[1][2]-p[0][2]).powi(2)).sqrt()
    }).sum::<f64>();
    let la = length(a); let lb = length(b);
    if !la.is_finite() || !lb.is_finite() || (la-lb).abs() > la.max(lb).max(1.0)*0.01 { return false; }
    let directed = |source: &[[f64;3]], target: &[[f64;3]]| source.iter()
        .map(|point| point_polyline_distance(*point, target)).fold(0.0, f64::max);
    directed(a,b).max(directed(b,a)) <= 0.5
}

fn startup_log(message: &str) {
    use std::io::Write;
    let path = std::env::temp_dir().join("MYcad-startup.log");
    if let Ok(mut file) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
        let _ = writeln!(file, "[{}] {}", chrono_free_timestamp(), message);
    }
}

fn chrono_free_timestamp() -> String {
    // Wall-clock timestamps make startup logs easier to correlate with Windows events.
    format!("{:?}", std::time::SystemTime::now())
}

#[cfg(target_os = "windows")]
fn show_startup_error(message: &str) {
    let title: Vec<u16> = "MYcad 启动失败".encode_utf16().chain(std::iter::once(0)).collect();
    let body: Vec<u16> = message.encode_utf16().chain(std::iter::once(0)).collect();
    #[link(name = "user32")]
    unsafe extern "system" {
        fn MessageBoxW(
            hwnd: *mut std::ffi::c_void,
            text: *const u16,
            caption: *const u16,
            kind: u32,
        ) -> i32;
    }
    unsafe {
        MessageBoxW(std::ptr::null_mut(), body.as_ptr(), title.as_ptr(), 0x10);
    }
}

fn main() -> eframe::Result<()> {
    std::panic::set_hook(Box::new(|panic| {
        let details = format!("程序发生 panic：{panic}");
        startup_log(&details);
        #[cfg(target_os = "windows")]
        show_startup_error(&details);
    }));
    startup_log("MYcad process started; initializing eframe/wgpu window.");

    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("MYcad")
            .with_inner_size([1500.0, 920.0])
            .with_min_inner_size([1100.0, 700.0])
            .with_visible(true),
        depth_buffer: 32,
        multisampling: 4,
        ..Default::default()
    };

    match eframe::run_native(
        "MYcad",
        options,
        Box::new(|cc| {
            startup_log("Native window created; initializing MYcad application and GPU resources.");
            Ok(Box::new(MyCadApp::new(cc)))
        }),
    ) {
        Ok(()) => {
            startup_log("MYcad closed normally.");
            Ok(())
        }
        Err(error) => {
            let details = format!("eframe/wgpu 启动失败：{error}");
            startup_log(&details);
            #[cfg(target_os = "windows")]
            show_startup_error(&details);
            Err(error)
        }
    }
}

struct ModelItem {
    hierarchy: Vec<String>,
    hierarchy_keys: Vec<String>,
    name: String,
    solid: Option<Solid>,
    visible: bool,
    bounds: [DVec3; 2],
    volume: f64,
    area: f64,
}

#[derive(Default)]
struct ModelTreeNode {
    name: String,
    identity_path: Vec<String>,
    children: Vec<ModelTreeNode>,
    child_lookup: std::collections::HashMap<String, usize>,
    direct_model_indices: Vec<usize>,
    model_indices: Vec<usize>,
}

enum ModelTreeAction {
    SetVisibility(Vec<usize>, bool),
    Select(usize),
}

fn build_model_tree(models: &[ModelItem]) -> ModelTreeNode {
    let mut root = ModelTreeNode { name: "文档".into(), ..Default::default() };
    for (model_index, model) in models.iter().enumerate() {
        let mut node = &mut root;
        for (segment_index, part) in model.hierarchy.iter().enumerate().filter(|(_, part)| !part.is_empty()) {
            let key = model.hierarchy_keys.get(segment_index).map(String::as_str).unwrap_or(part);
            let index = if let Some(&index) = node.child_lookup.get(key) {
                index
            } else {
                let mut identity_path = node.identity_path.clone();
                identity_path.push(key.to_string());
                node.children.push(ModelTreeNode {
                    name: part.clone(),
                    identity_path,
                    ..Default::default()
                });
                let index = node.children.len() - 1;
                node.child_lookup.insert(key.to_string(), index);
                index
            };
            node = &mut node.children[index];
        }
        node.direct_model_indices.push(model_index);
    }
    fn collect_indices(node: &mut ModelTreeNode) {
        node.model_indices.clone_from(&node.direct_model_indices);
        for child in &mut node.children {
            collect_indices(child);
            node.model_indices.extend(child.model_indices.iter().copied());
        }
    }
    collect_indices(&mut root);
    root
}

fn draw_model_tree_node(
    ui: &mut egui::Ui,
    node: &ModelTreeNode,
    models: &[ModelItem],
    actions: &mut Vec<ModelTreeAction>,
) {
    for child in &node.children {
        let all_visible = !child.model_indices.is_empty()
            && child.model_indices.iter().all(|&index| models.get(index).is_some_and(|model| model.visible));
        let mut visible = all_visible;
        // A scope constrains horizontal sizing without fixing row height. This is
        // important: expanded CollapsingHeaders must still reserve their full
        // vertical content, while long RVM names cannot widen the tree.
        let row_width = ui.available_width().clamp(1.0, 340.0);
        ui.scope(|row_ui| {
            row_ui.set_width(row_width);
            row_ui.set_max_width(row_width);
            row_ui.set_min_width(0.0);
            row_ui.horizontal(|row_ui| {
                row_ui.set_max_width(row_width);
                if row_ui.checkbox(&mut visible, "").on_hover_text("显示/隐藏此组及其全部子零件").changed() {
                    actions.push(ModelTreeAction::SetVisibility(child.model_indices.clone(), visible));
                }
                let available = row_ui.available_width().max(1.0);
                let max_chars = ((available - 28.0) / 8.0).floor().clamp(4.0, 24.0) as usize;
                let display_name: String = child.name.chars().take(max_chars).collect();
                let display_name = if child.name.chars().count() > max_chars {
                    format!("{display_name}…")
                } else {
                    display_name
                };
                let header = egui::CollapsingHeader::new(display_name)
                    .id_salt(child.identity_path.clone())
                    .default_open(child.identity_path.len() <= 2)
                    .show(row_ui, |ui| {
                        ui.set_max_width(row_width);
                        ui.set_min_width(0.0);
                        draw_model_tree_node(ui, child, models, actions)
                    });
                header.header_response.on_hover_text(&child.name);
            });
        });
    }
    for &index in &node.direct_model_indices {
        let Some(model) = models.get(index) else { continue };
        let mut visible = model.visible;
        let mut selected = false;
        let row_width = ui.available_width().clamp(1.0, 340.0);
        ui.scope(|row_ui| {
            row_ui.set_width(row_width);
            row_ui.set_max_width(row_width);
            row_ui.set_min_width(0.0);
            row_ui.horizontal(|row_ui| {
                row_ui.set_max_width(row_width);
                if row_ui.checkbox(&mut visible, "").changed() {
                    actions.push(ModelTreeAction::SetVisibility(vec![index], visible));
                }
                let label_width = row_ui.available_width().max(1.0);
                let response = row_ui.add_sized(
                    [label_width, 20.0],
                    egui::Label::new(format!("◇ {}", model.name)).truncate(),
                );
                selected = response.on_hover_text(&model.name).clicked();
            });
        });
        if selected {
            actions.push(ModelTreeAction::Select(index));
        }
    }
}

struct ModelMetrics {
    hierarchy: Vec<String>,
    hierarchy_keys: Vec<String>,
    name: String,
    bounds: [DVec3; 2],
    volume: f64,
    area: f64,
}

#[derive(Clone, Copy)]
struct FaceInfo {
    area: f64,
    center: DVec3,
}

enum StepLoadMessage {
    Metadata {
        metrics: Vec<ModelMetrics>,
        step_parse: Duration,
    },
    MeshBatch {
        meshes: Vec<Mesh>,
        model_vertices: Vec<(Vec<GpuVertex>, Vec<GpuVertex>)>,
    },
    FaceDetails {
        details: Vec<std::collections::HashMap<u64, FaceInfo>>,
        volume_area: Vec<(f64, f64)>,
    },
    Completed {
        brep: Vec<u8>,
        brep_serialize: Duration,
        mesh_and_staging: Duration,
        elapsed: Duration,
    },
    Imported {
        source_label: String,
        models: Vec<ImportedModel>,
        diagnostics: Vec<String>,
        elapsed: Duration,
    },
    Failed(String),
}

#[derive(Clone, Copy)]
struct Camera {
    target: DVec3,
    distance: f64,
    yaw: f64,
    pitch: f64,
    orthographic: bool,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            target: DVec3::ZERO,
            distance: 260.0,
            yaw: 0.78,
            pitch: 0.55,
            orthographic: true,
        }
    }
}

impl Camera {
    fn direction(self) -> DVec3 {
        DVec3::new(
            self.pitch.cos() * self.yaw.cos(),
            self.pitch.cos() * self.yaw.sin(),
            self.pitch.sin(),
        )
        .normalize()
    }

    fn matrices(self, aspect: f64, model_radius: f64) -> (cadrum::DMat4, cadrum::DMat4) {
        let direction = self.direction();
        let eye = self.target + direction * self.distance;
        let up = if direction.dot(DVec3::Z).abs() > 0.985 {
            DVec3::Y
        } else {
            DVec3::Z
        };
        let forward = (self.target - eye).normalize();
        let right = forward.cross(up).normalize();
        let camera_up = right.cross(forward);
        let view = cadrum::DMat4::from_cols_array(&[
            right.x, camera_up.x, -forward.x, 0.0,
            right.y, camera_up.y, -forward.y, 0.0,
            right.z, camera_up.z, -forward.z, 0.0,
            -right.dot(eye), -camera_up.dot(eye), forward.dot(eye), 1.0,
        ]);
        let near = (model_radius * 0.0005).max(0.001);
        let far = (self.distance + model_radius * 20.0).max(near * 100.0);
        let f = 1.0 / (45.0_f64.to_radians() * 0.5).tan();
        let projection = if self.orthographic {
            // CAD-friendly orthographic projection: zoom is controlled by camera distance.
            let half_height = (self.distance * 0.38).max(model_radius * 0.015).max(0.001);
            cadrum::DMat4::from_cols_array(&[
                1.0 / (half_height * aspect.max(0.01)), 0.0, 0.0, 0.0,
                0.0, 1.0 / half_height, 0.0, 0.0,
                0.0, 0.0, 1.0 / (near - far), 0.0,
                0.0, 0.0, near / (near - far), 1.0,
            ])
        } else {
            cadrum::DMat4::from_cols_array(&[
                f / aspect.max(0.01), 0.0, 0.0, 0.0,
                0.0, f, 0.0, 0.0,
                0.0, 0.0, far / (near - far), -1.0,
                0.0, 0.0, (near * far) / (near - far), 0.0,
            ])
        };
        (projection * view, view)
    }
}

const VERTEX_ATTRIBUTES: [wgpu::VertexAttribute; 3] =
    wgpu::vertex_attr_array![0 => Float32x4, 1 => Float32x4, 2 => Float32x4];
const VERTEX_BUFFER_LAYOUT: [Option<wgpu::VertexBufferLayout<'static>>; 1] =
    [Some(wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<GpuVertex>() as u64,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &VERTEX_ATTRIBUTES,
    })];

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct GpuVertex {
    world_position: [f32; 4],
    color: [f32; 4],
    normal: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct CameraUniform {
    view_projection: [[f32; 4]; 4],
    camera_position: [f32; 4],
}

struct ModelRenderBuffer {
    triangle_buffer: wgpu::Buffer,
    line_buffer: wgpu::Buffer,
    triangle_capacity: u64,
    line_capacity: u64,
    triangle_count: u32,
    line_count: u32,
}

impl ModelRenderBuffer {
    fn new(device: &wgpu::Device) -> Self {
        let empty_buffer = || device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("MYcad per-solid vertex buffer"),
            size: 4,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        Self {
            triangle_buffer: empty_buffer(),
            line_buffer: empty_buffer(),
            triangle_capacity: 4,
            line_capacity: 4,
            triangle_count: 0,
            line_count: 0,
        }
    }

    fn update(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, triangles: &[GpuVertex], lines: &[GpuVertex]) {
        RenderBuffers::upload(device, queue, &mut self.triangle_buffer, &mut self.triangle_capacity, triangles, "MYcad solid vertices");
        RenderBuffers::upload(device, queue, &mut self.line_buffer, &mut self.line_capacity, lines, "MYcad solid edge vertices");
        self.triangle_count = triangles.len() as u32;
        self.line_count = lines.len() as u32;
    }
}

struct RenderBuffers {
    triangle_pipeline: wgpu::RenderPipeline,
    line_pipeline: wgpu::RenderPipeline,
    camera_bind_group: wgpu::BindGroup,
    camera_buffer: wgpu::Buffer,
    batch_buffers: Vec<Option<ModelRenderBuffer>>,
    upload_cursor: usize,
    grid_buffer: wgpu::Buffer,
    grid_capacity: u64,
    grid_count: u32,
}

impl RenderBuffers {
    fn new(device: &wgpu::Device, target_format: wgpu::TextureFormat) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("MYcad CAD viewport shader"),
            source: wgpu::ShaderSource::Wgsl(
                r#"
struct VertexOut {
    @builtin(position) position: vec4<f32>,
    @location(0) color: vec4<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) world_position: vec3<f32>,
};

struct Camera {
    view_projection: mat4x4<f32>,
    camera_position: vec4<f32>,
};
@group(0) @binding(0) var<uniform> camera: Camera;

@vertex
fn vs_main(
    @location(0) world_position: vec4<f32>,
    @location(1) color: vec4<f32>,
    @location(2) normal: vec4<f32>
) -> VertexOut {
    var out: VertexOut;
    out.position = camera.view_projection * world_position;
    out.color = color;
    out.normal = normal.xyz;
    out.world_position = world_position.xyz;
    return out;
}

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    // Lines and grid vertices carry a zero normal and keep their authored color.
    let normal_length = length(in.normal);
    if normal_length < 0.001 {
        return in.color;
    }

    let n = normalize(in.normal);
    let light_dir = normalize(vec3<f32>(-0.45, -0.55, 0.72));
    let fill_dir = normalize(vec3<f32>(0.60, 0.35, 0.55));
    let view_dir = normalize(camera.camera_position.xyz - in.world_position);
    let diffuse = max(dot(n, light_dir), 0.0);
    let fill = max(dot(n, fill_dir), 0.0);

    // Blinn-Phong highlight adds a controlled CAD-style polished-metal sheen.
    let half_vector = normalize(light_dir + view_dir);
    let specular = pow(max(dot(n, half_vector), 0.0), 48.0) * 0.32;
    let rim = pow(1.0 - max(dot(n, view_dir), 0.0), 3.0) * 0.06;
    let illumination = 0.38 + 0.55 * diffuse + 0.16 * fill;
    let base = in.color.rgb * illumination;
    let highlight = vec3<f32>(1.0, 0.96, 0.88) * (specular + rim);
    let lit = min(base + highlight, vec3<f32>(1.0));
    return vec4<f32>(lit, in.color.a);
}
"#.into(),
            ),
        });

        let camera_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("MYcad camera uniform layout"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let camera_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("MYcad camera uniform buffer"),
            size: std::mem::size_of::<CameraUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let camera_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("MYcad camera uniform bind group"),
            layout: &camera_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: camera_buffer.as_entire_binding(),
            }],
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("MYcad viewport pipeline layout"),
            bind_group_layouts: &[Some(&camera_layout)],
            immediate_size: 0,
        });

        let make_vertex_state = || wgpu::VertexState {
            module: &shader,
            entry_point: Some("vs_main"),
            compilation_options: Default::default(),
            buffers: &VERTEX_BUFFER_LAYOUT,
        };
        let depth = Some(wgpu::DepthStencilState {
            format: wgpu::TextureFormat::Depth32Float,
            depth_write_enabled: Some(true),
            depth_compare: Some(wgpu::CompareFunction::LessEqual),
            stencil: Default::default(),
            bias: Default::default(),
        });
        let triangle_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("MYcad shaded solid pipeline"),
            layout: Some(&layout),
            vertex: make_vertex_state(),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: depth,
            multisample: wgpu::MultisampleState { count: 4, ..Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_main"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            multiview_mask: None,
            cache: None,
        });

        let line_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("MYcad topology edge pipeline"),
            layout: Some(&layout),
            vertex: make_vertex_state(),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::LineList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: Default::default(),
                // wgpu forbids depth bias for LineList topology.
                // Keep depth testing enabled; use zero bias for topology edges.
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState { count: 4, ..Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_main"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            multiview_mask: None,
            cache: None,
        });

        let grid_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("MYcad grid and axis vertices"),
            size: 4,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        Self {
            triangle_pipeline,
            line_pipeline,
            camera_bind_group,
            camera_buffer,
            batch_buffers: Vec::new(),
            upload_cursor: 0,
            grid_buffer,
            grid_capacity: 4,
            grid_count: 0,
        }
    }

    fn upload(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        buffer: &mut wgpu::Buffer,
        capacity: &mut u64,
        vertices: &[GpuVertex],
        label: &'static str,
    ) {
        if vertices.is_empty() {
            return;
        }
        let bytes = bytemuck::cast_slice(vertices);
        let required = bytes.len() as u64;
        if required > *capacity {
            *capacity = required.next_power_of_two();
            *buffer = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(label),
                size: *capacity,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
        }
        queue.write_buffer(buffer, 0, bytes);
    }

    fn update(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        models: &[(Vec<GpuVertex>, Vec<GpuVertex>)],
        dirty_models: &mut [bool],
        grid: Option<&[GpuVertex]>,
    ) -> bool {
        const UPLOAD_BUDGET_BYTES: usize = 16 * 1024 * 1024;
        const MAX_BATCHES_PER_FRAME: usize = 128;
        const MODELS_PER_DRAW_BATCH: usize = 32;
        let model_count = models.len();
        let batch_count = (model_count + MODELS_PER_DRAW_BATCH - 1) / MODELS_PER_DRAW_BATCH;
        self.batch_buffers.truncate(batch_count);
        self.batch_buffers.resize_with(batch_count, || None);

        // Merge adjacent solids into a shared GPU buffer. Visibility and selection
        // remain per-solid in the CPU cache; only the affected 32-solid batch is
        // rebuilt. This cuts draw calls from O(solids) to O(solids / 32).
        if batch_count == 0 {
            self.upload_cursor = 0;
        } else {
            let start = self.upload_cursor % batch_count;
            let mut uploaded_bytes = 0usize;
            let mut uploaded_batches = 0usize;
            for offset in 0..batch_count {
                let batch_index = (start + offset) % batch_count;
                let first = batch_index * MODELS_PER_DRAW_BATCH;
                let end = (first + MODELS_PER_DRAW_BATCH).min(model_count);
                if !dirty_models[first..end].iter().any(|dirty| *dirty) {
                    continue;
                }

                let triangle_count: usize = models[first..end].iter().map(|m| m.0.len()).sum();
                let line_count: usize = models[first..end].iter().map(|m| m.1.len()).sum();
                let bytes = (triangle_count + line_count)
                    .saturating_mul(std::mem::size_of::<GpuVertex>());
                if uploaded_batches > 0
                    && (uploaded_batches >= MAX_BATCHES_PER_FRAME
                        || uploaded_bytes.saturating_add(bytes) > UPLOAD_BUDGET_BYTES)
                {
                    self.upload_cursor = batch_index;
                    break;
                }

                let mut triangles = Vec::with_capacity(triangle_count);
                let mut lines = Vec::with_capacity(line_count);
                for (model_triangles, model_lines) in &models[first..end] {
                    triangles.extend_from_slice(model_triangles);
                    lines.extend_from_slice(model_lines);
                }
                let buffer = self.batch_buffers[batch_index]
                    .get_or_insert_with(|| ModelRenderBuffer::new(device));
                buffer.update(device, queue, &triangles, &lines);
                dirty_models[first..end].fill(false);
                uploaded_bytes = uploaded_bytes.saturating_add(bytes);
                uploaded_batches += 1;
                self.upload_cursor = (batch_index + 1) % batch_count;
            }
        }
        if let Some(grid) = grid {
            if grid.is_empty() {
                // An empty upload means the user disabled the grid. Clear the draw
                // count explicitly; retaining the previous count leaves stale lines.
                self.grid_count = 0;
            } else {
                Self::upload(device, queue, &mut self.grid_buffer, &mut self.grid_capacity, grid, "MYcad grid vertices");
                self.grid_count = grid.len() as u32;
            }
        }
        dirty_models.iter().any(|dirty| *dirty)
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum DisplayMode {
    Shaded,
    ShadedWithEdges,
    Wireframe,
}

struct ViewportCallback {
    buffers: Arc<Mutex<RenderBuffers>>,
    display_mode: DisplayMode,
}

impl CallbackTrait for ViewportCallback {
    fn paint(
        &self,
        _info: PaintCallbackInfo,
        render_pass: &mut wgpu::RenderPass<'static>,
        _resources: &CallbackResources,
    ) {
        let Ok(buffers) = self.buffers.lock() else { return };
        render_pass.set_bind_group(0, &buffers.camera_bind_group, &[]);
        if self.display_mode != DisplayMode::Wireframe {
            render_pass.set_pipeline(&buffers.triangle_pipeline);
            for batch in buffers.batch_buffers.iter().flatten() {
                if batch.triangle_count > 0 {
                    render_pass.set_vertex_buffer(0, batch.triangle_buffer.slice(..));
                    render_pass.draw(0..batch.triangle_count, 0..1);
                }
            }
        }
        if self.display_mode != DisplayMode::Shaded {
            render_pass.set_pipeline(&buffers.line_pipeline);
            for batch in buffers.batch_buffers.iter().flatten() {
                if batch.line_count > 0 {
                    render_pass.set_vertex_buffer(0, batch.line_buffer.slice(..));
                    render_pass.draw(0..batch.line_count, 0..1);
                }
            }
        }
        if buffers.grid_count > 0 {
            render_pass.set_vertex_buffer(0, buffers.grid_buffer.slice(..));
            render_pass.draw(0..buffers.grid_count, 0..1);
        }
    }
}

struct MyCadApp {
    models: Vec<ModelItem>,
    model_tree_cache: Option<ModelTreeNode>,
    meshes: Vec<Mesh>,
    total_triangles: usize,
    visible_triangles: usize,
    visible_model_count: usize,
    model_vertex_cache: Vec<(Vec<GpuVertex>, Vec<GpuVertex>)>,
    face_details_by_model: Vec<std::collections::HashMap<u64, FaceInfo>>,
    source_brep: Option<Arc<Vec<u8>>>,
    dirty_models: Vec<bool>,
    gpu_dirty_models: Vec<bool>,
    grid_dirty: bool,
    selected_model: Option<usize>,
    selected_face: Option<u64>,
    selected_edge: Option<usize>,
    edge_selection_mode: bool,
    current_file: Option<PathBuf>,
    log: Vec<String>,
    status: String,
    camera: Camera,
    show_grid: bool,
    display_mode: DisplayMode,
    render_dirty: bool,
    geometry_dirty: bool,
    last_aspect: f32,
    gpu_device: wgpu::Device,
    gpu_queue: wgpu::Queue,
    gpu_buffers: Arc<Mutex<RenderBuffers>>,
    pending_load: Option<mpsc::Receiver<StepLoadMessage>>,
    loading_path: Option<PathBuf>,
    loading_started: Option<Instant>,
    weld_candidates: Vec<JointCandidate>,
    weld_path_evidence: Vec<mycad_ship_weld::detect_edge_face::EdgeFacePathEvidence>,
    weld_edge_edge_evidence: Vec<mycad_ship_weld::EdgeEdgePathEvidence>,
    weld_project: mycad_ship_weld::WeldProject,
    current_model_revision: Option<String>,
    weld_report_archive: mycad_ship_weld::WeldProductionReportArchive,
    weld_frame_evidence: std::collections::BTreeMap<String, mycad_ship_weld::WeldFrameEvidence>,
    weld_frame_selections: std::collections::BTreeMap<String, usize>,
}

impl MyCadApp {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        startup_log("MyCadApp::new entered.");
        cc.egui_ctx.set_visuals(egui::Visuals::dark());
        let render_state = cc.wgpu_render_state.as_ref().unwrap_or_else(|| {
            panic!("MYcad 未获得 eframe wgpu 渲染设备；请检查显卡驱动和图形后端。")
        });
        startup_log("eframe wgpu render state acquired; creating CAD render pipelines.");
        let gpu_buffers = Arc::new(Mutex::new(RenderBuffers::new(
            &render_state.device,
            render_state.target_format,
        )));

        let mut app = Self {
            models: Vec::new(),
            model_tree_cache: None,
            meshes: Vec::new(),
            total_triangles: 0,
            visible_triangles: 0,
            visible_model_count: 0,
            model_vertex_cache: Vec::new(),
            face_details_by_model: Vec::new(),
            source_brep: None,
            dirty_models: Vec::new(),
            gpu_dirty_models: Vec::new(),
            grid_dirty: true,
            selected_model: None,
            selected_face: None,
            selected_edge: None,
            edge_selection_mode: false,
            current_file: None,
            log: vec!["MYcad Rust CAD application started.".into()],
            status: "就绪".into(),
            camera: Camera::default(),
            show_grid: true,
            display_mode: DisplayMode::ShadedWithEdges,
            render_dirty: true,
            geometry_dirty: true,
            last_aspect: 0.0,
            gpu_device: render_state.device.clone(),
            gpu_queue: render_state.queue.clone(),
            gpu_buffers,
            pending_load: None,
            loading_path: None,
            loading_started: None,
            weld_candidates: Vec::new(),
            weld_path_evidence: Vec::new(),
            weld_edge_edge_evidence: Vec::new(),
            weld_project: mycad_ship_weld::WeldProject::default(),
            current_model_revision: None,
            weld_report_archive: mycad_ship_weld::new_weld_production_report_archive("mycad-weld-reports")
                .expect("static archive identity is valid"),
            weld_frame_evidence: std::collections::BTreeMap::new(),
            weld_frame_selections: std::collections::BTreeMap::new(),
        };
        startup_log("GPU pipelines initialized; creating the built-in demo solid.");
        app.add_demo_model();
        startup_log("Built-in demo solid and mesh initialized; desktop UI is ready.");
        app
    }

    fn mark_model_dirty(&mut self, index: usize) {
        if index < self.dirty_models.len() {
            self.dirty_models[index] = true;
        }
        if index < self.gpu_dirty_models.len() {
            self.gpu_dirty_models[index] = true;
        }
    }

    fn mark_all_models_dirty(&mut self) {
        self.dirty_models.resize(self.meshes.len(), true);
        self.dirty_models.fill(true);
        self.gpu_dirty_models.resize(self.meshes.len(), true);
        self.gpu_dirty_models.fill(true);
    }

    fn log(&mut self, message: impl Into<String>) {
        self.log.push(message.into());
        if self.log.len() > 500 {
            self.log.remove(0);
        }
    }

    fn add_demo_model(&mut self) {
        startup_log("Creating demo OCCT solid.");
        let solid = Solid::cube(
            DVec3::new(-40.0, -27.5, -17.5),
            DVec3::new(40.0, 27.5, 17.5),
        )
        .color("#8aa9c9");
        let metrics = ModelMetrics {
            hierarchy: vec!["示例文档".into()],
            hierarchy_keys: vec!["demo-document".into()],
            name: "示例零件（长方体）".into(),
            bounds: solid.bounding_box(),
            volume: solid.volume(),
            area: solid.area(),
        };
        self.face_details_by_model = vec![solid.iter_face().map(|face| (face.id(), FaceInfo {
            area: face.area(),
            center: face.center(),
        })).collect()];
        self.models.push(ModelItem {
            hierarchy: vec!["示例文档".into()],
            hierarchy_keys: vec!["demo-document".into()],
            name: "示例零件（长方体）".into(),
            solid: Some(solid),
            visible: true,
            bounds: metrics.bounds,
            volume: metrics.volume,
            area: metrics.area,
        });
        self.model_tree_cache = None;
        self.selected_model = Some(0);
        startup_log("Demo OCCT solid created; tessellating initial viewport mesh.");
        self.rebuild_mesh();
        self.fit_all();
        self.log("已创建示例实体。打开 STEP 文件可载入实际模型。");
    }

    fn rebuild_mesh(&mut self) {
        let mut meshes = Vec::with_capacity(self.models.len());
        for (index, item) in self.models.iter().enumerate() {
            let Some(solid) = item.solid.as_ref() else {
                self.status = format!("实体 {} 尚未恢复内核几何", index + 1);
                return;
            };
            match Solid::mesh(std::iter::once(solid), cadrum::Tessellation { deflection_linear: 0.0008, deflection_angular: 0.15, relative_linear: true }) {
                Ok(mesh) => meshes.push(mesh),
                Err(error) => {
                    self.meshes.clear();
                    self.status = format!("实体 {} 三角网格生成失败：{error:?}", index + 1);
                    self.log(self.status.clone());
                    self.render_dirty = true;
                    return;
                }
            }
        }
        self.meshes = meshes;
        self.total_triangles = self.meshes.iter().map(|mesh| mesh.indices.len() / 3).sum();
        self.visible_triangles = self.total_triangles;
        self.visible_model_count = self.models.iter().filter(|model| model.visible).count();
        self.model_vertex_cache = vec![(Vec::new(), Vec::new()); self.meshes.len()];
        self.dirty_models = vec![true; self.meshes.len()];
        self.gpu_dirty_models = vec![true; self.meshes.len()];
        self.grid_dirty = true;
        self.geometry_dirty = true;
        self.status = format!("网格更新完成：{} 个独立实体网格", self.meshes.len());
        self.render_dirty = true;
    }

    fn detect_weld_candidates(&mut self) {
        use std::collections::BTreeMap;

        // STEP solids and imported mesh primitives may contain several geometry
        // fragments for one source component. Aggregate by stable hierarchy keys
        // so the weld engine sees components, not arbitrary tessellation chunks.
        let mut grouped: BTreeMap<String, MemberRef> = BTreeMap::new();
        for (index, model) in self.models.iter().enumerate() {
            if model.hierarchy_keys.first().is_some_and(|key| key == "mycad-weld-artifact") {
                continue;
            }
            let document = source_document_for_model(model, self.current_file.as_ref());
            let node_key = if model.hierarchy_keys.is_empty() {
                format!("{document}/unkeyed-primitive:{index}:{}", model.name)
            } else {
                format!("{document}/{}", model.hierarchy_keys.join("/"))
            };
            let mut hash = 0xcbf29ce484222325_u64;
            for byte in node_key.bytes() {
                hash ^= byte as u64;
                hash = hash.wrapping_mul(0x100000001b3);
            }
            let id = MemberId(format!("member-{hash:016x}"));
            let [min, max] = model.bounds;
            let bounds_min_mm = [min.x, min.y, min.z];
            let bounds_max_mm = [max.x, max.y, max.z];
            if bounds_min_mm.iter().chain(bounds_max_mm.iter()).any(|v| !v.is_finite()) {
                continue;
            }

            grouped.entry(node_key.clone()).and_modify(|member| {
                for axis in 0..3 {
                    member.bounds_min_mm[axis] = member.bounds_min_mm[axis].min(bounds_min_mm[axis]);
                    member.bounds_max_mm[axis] = member.bounds_max_mm[axis].max(bounds_max_mm[axis]);
                }
            }).or_insert_with(|| MemberRef {
                id,
                source_document: document,
                source_node_key: node_key,
                display_name: model.hierarchy.last().cloned().unwrap_or_else(|| model.name.clone()),
                kind: member_kind_from_name(model.hierarchy.last().map(String::as_str).unwrap_or(&model.name)),
                thickness_mm: None,
                material: None,
                bounds_min_mm,
                bounds_max_mm,
            });
        }

        // Index source B-Reps once by stable member identity. This avoids
        // rescanning and re-hashing every imported primitive for every candidate pair.
        let mut model_indices_by_member: BTreeMap<String, Vec<usize>> = BTreeMap::new();
        for (index, model) in self.models.iter().enumerate() {
            if model.hierarchy_keys.first().is_some_and(|key| key == "mycad-weld-artifact") {
                continue;
            }
            let document = source_document_for_model(model, self.current_file.as_ref());
            let key = if model.hierarchy_keys.is_empty() {
                format!("{document}/unkeyed-primitive:{index}:{}", model.name)
            } else {
                format!("{document}/{}", model.hierarchy_keys.join("/"))
            };
            let mut hash = 0xcbf29ce484222325_u64;
            for byte in key.bytes() { hash ^= byte as u64; hash = hash.wrapping_mul(0x100000001b3); }
            model_indices_by_member.entry(format!("member-{hash:016x}")).or_default().push(index);
        }

        let mut members: Vec<MemberRef> = grouped.into_values().collect();
        // Infer thickness only from a complete single-solid member B-Rep. Fragmented
        // members are left unresolved rather than combining unrelated face pairs.
        let mut thickness_notes = Vec::new();
        for member in &mut members {
            if !matches!(&member.kind, MemberKind::Plate) { continue; }
            let matching_solids = model_indices_by_member.get(&member.id.0)
                .into_iter().flatten()
                .filter_map(|index| self.models[*index].solid.as_ref())
                .collect::<Vec<_>>();
            if matching_solids.len() == 1 {
                let (enriched, report) = mycad_ship_weld::enrich_member_from_brep_mm(
                    member, matching_solids[0], mycad_ship_weld::ThicknessConfig::default(),
                );
                if let Some(thickness) = report.thickness.estimate_mm {
                    thickness_notes.push(format!(
                        "板材厚度证据：{} · {:.3} mm",
                        member.display_name, thickness
                    ));
                }
                *member = enriched;
            }
        }
        for note in thickness_notes { self.log(note); }

        match detect_candidates(&members, DetectionOptions {
            proximity_tolerance_mm: 1.0,
            minimum_overlap_mm: 0.5,
        }) {
            Ok(candidates) => {
                let count = candidates.len();
                self.weld_candidates = candidates;
                let mut geometric_paths = Vec::new();
                let mut edge_edge_paths = Vec::new();
                let mut weld_records = Vec::new();
                let mut conversion_errors = Vec::new();
                for candidate in &self.weld_candidates {
                    let Some(member_a) = members.iter().find(|m| m.id == candidate.member_a) else { continue; };
                    let Some(member_b) = members.iter().find(|m| m.id == candidate.member_b) else { continue; };
                    let solids_a = model_indices_by_member.get(&candidate.member_a.0)
                        .into_iter().flatten()
                        .filter_map(|index| self.models[*index].solid.as_ref())
                        .collect::<Vec<_>>();
                    let solids_b = model_indices_by_member.get(&candidate.member_b.0)
                        .into_iter().flatten()
                        .filter_map(|index| self.models[*index].solid.as_ref())
                        .collect::<Vec<_>>();
                    for solid_a in &solids_a {
                        for solid_b in &solids_b {
                            match mycad_ship_weld::recognize_member_pair_records(
                                member_a, solid_a, member_b, solid_b,
                                mycad_ship_weld::EdgeFaceConfig::default(),
                                mycad_ship_weld::EdgeEdgeConfig::default(),
                            ) {
                                Ok(pair_result) => {
                                    geometric_paths.extend(pair_result.recognition.edge_face.paths.iter().cloned());
                                    geometric_paths.extend(pair_result.recognition.lap_edge_face.paths.iter().cloned());
                                    edge_edge_paths.extend(pair_result.recognition.edge_edge.paths.iter().cloned());
                                    weld_records.extend(pair_result.records);
                                }
                                Err(error) => conversion_errors.push(format!(
                                    "焊缝候选路径转换失败（{} ↔ {}）：{error:?}",
                                    member_a.display_name, member_b.display_name,
                                )),
                            }
                        }
                    }
                }
                for message in conversion_errors {
                    self.log(message);
                }
                self.weld_path_evidence = geometric_paths;
                self.weld_edge_edge_evidence = edge_edge_paths;
                let previous_terminal_records = std::mem::take(&mut self.weld_project.welds)
                    .into_iter()
                    .filter(|record| matches!(
                        record.review_status,
                        mycad_ship_weld::ReviewStatus::Accepted | mycad_ship_weld::ReviewStatus::Rejected
                    ))
                    .collect::<Vec<_>>();
                let mut next_project = mycad_ship_weld::WeldProject {
                    schema_version: mycad_ship_weld::SCHEMA_VERSION,
                    units: "mm".into(),
                    members,
                    welds: Vec::new(),
                };
                let current_member_ids = next_project.members.iter().map(|member| member.id.0.clone())
                    .collect::<std::collections::BTreeSet<_>>();
                let previous_terminal_records = previous_terminal_records.into_iter().filter(|record| {
                    record.validate().is_ok()
                        && current_member_ids.contains(&record.member_a.0)
                        && record.member_b.as_ref().is_none_or(|member_b| current_member_ids.contains(&member_b.0))
                }).collect::<Vec<_>>();
                if let Err(error) = mycad_ship_weld::append_review_records(
                    &mut next_project, previous_terminal_records,
                ) {
                    self.log(format!("保留既有审核记录失败：{error:?}"));
                }
                if let Err(error) = mycad_ship_weld::append_review_records(
                    &mut next_project, weld_records,
                ) {
                    self.log(format!("新增识别记录写入失败：{error:?}"));
                }
                self.weld_project = next_project;
                self.current_model_revision = None;
                self.weld_frame_evidence.clear();
                self.weld_frame_selections.clear();
                let message = format!(
                    "焊缝识别完成：{} 个构件，{} 组空间候选，{} 条边-面路径、{} 条边-边路径，生成 {} 条待审核工程记录",
                    self.weld_project.members.len(), count, self.weld_path_evidence.len(), self.weld_edge_edge_evidence.len(), self.weld_project.welds.len()
                );
                self.status = message.clone();
                self.log(message);
            }
            Err(error) => {
                self.weld_candidates.clear();
                self.weld_path_evidence.clear();
                self.weld_edge_edge_evidence.clear();
                // Keep the previously reviewed project intact if a new recognition
                // attempt fails; an import/geometry error must not erase decisions.
                self.status = format!("焊缝候选识别失败：{error:?}");
                self.log(self.status.clone());
            }
        }
    }

    fn analyze_weld_frame(&mut self, weld_id: &str) {
        self.weld_frame_evidence.remove(weld_id);
        self.weld_frame_selections.remove(weld_id);
        if self.pending_load.is_some() {
            self.status = "模型仍在加载；暂不分析焊缝截面方向".into();
            self.log(self.status.clone());
            return;
        }
        if self.current_model_revision.is_none() {
            self.status = "请先刷新模型版本指纹，再分析焊缝截面方向".into();
            self.log(self.status.clone());
            return;
        }
        let Some(record) = self.weld_project.welds.iter().find(|weld| weld.id.0 == weld_id).cloned() else {
            self.status = format!("找不到焊缝记录：{weld_id}");
            self.log(self.status.clone());
            return;
        };
        if record.path.closed {
            self.status = "当前实体构建器不支持闭合焊缝路径；未生成方向候选".into();
            self.log(self.status.clone());
            return;
        }
        let indices_a = self.models.iter().enumerate()
            .filter(|(index, model)| member_id_for_model(model, *index, self.current_file.as_ref()) == record.member_a.0)
            .map(|(index, _)| index).collect::<Vec<_>>();
        let indices_b = record.member_b.as_ref().map(|member_b| self.models.iter().enumerate()
            .filter(|(index, model)| member_id_for_model(model, *index, self.current_file.as_ref()) == member_b.0)
            .map(|(index, _)| index).collect::<Vec<_>>()).unwrap_or_default();
        if indices_a.len() != 1 || indices_b.len() != 1 {
            self.status = format!("母材定位不唯一：A={} 个几何实体，B={} 个几何实体；拒绝猜测合并", indices_a.len(), indices_b.len());
            self.log(self.status.clone());
            self.weld_frame_evidence.remove(weld_id);
            self.weld_frame_selections.remove(weld_id);
            return;
        }
        let Some(solid_a) = self.models[indices_a[0]].solid.as_ref() else {
            self.status = "母材 A 尚无可用 B-Rep".into(); self.log(self.status.clone()); return;
        };
        let Some(solid_b) = self.models[indices_b[0]].solid.as_ref() else {
            self.status = "母材 B 尚无可用 B-Rep".into(); self.log(self.status.clone()); return;
        };
        let report = mycad_ship_weld::detect_edge_face::find_edge_face_paths(
            solid_a, solid_b, mycad_ship_weld::EdgeFaceConfig::default(),
        );
        let matches = report.paths.iter().filter(|path| weld_path_matches(
            &record.path.points_mm, &path.path_points_mm,
        )).collect::<Vec<_>>();
        if matches.len() != 1 {
            self.status = format!("无法唯一关联焊缝与 B-Rep 面证据：匹配 {} 条路径；拒绝自动选择", matches.len());
            self.log(self.status.clone());
            self.weld_frame_evidence.remove(weld_id);
            self.weld_frame_selections.remove(weld_id);
            return;
        }
        let path = matches[0];
        let (normal_a, normal_b) = if path.source_is_solid_a {
            (solid_a.iter_face().find(|face| face.id() == path.source_face_topology_id)
                .and_then(|face| face.surface()).map(|surface| surface.axis_z),
             solid_b.iter_face().find(|face| face.id() == path.target_face_topology_id)
                .and_then(|face| face.surface()).map(|surface| surface.axis_z))
        } else {
            (solid_a.iter_face().find(|face| face.id() == path.target_face_topology_id)
                .and_then(|face| face.surface()).map(|surface| surface.axis_z),
             solid_b.iter_face().find(|face| face.id() == path.source_face_topology_id)
                .and_then(|face| face.surface()).map(|surface| surface.axis_z))
        };
        let (Some(normal_a), Some(normal_b)) = (normal_a, normal_b) else {
            self.status = "无法从当前 B-Rep 拓扑恢复两侧平面法向；拒绝生成方向假设".into();
            self.log(self.status.clone());
            return;
        };
        let vector = |v: DVec3| [v.x, v.y, v.z];
        match mycad_ship_weld::fillet_frame_hypotheses(
            &record.path.points_mm, vector(normal_a), vector(normal_b), 5.0,
        ) {
            Ok(evidence) => {
                self.weld_frame_evidence.insert(weld_id.to_string(), evidence);
                // usize::MAX is an explicit "not selected" state. Never default
                // to the first sign hypothesis for a production weld.
                self.weld_frame_selections.insert(weld_id.to_string(), usize::MAX);
                self.status = format!("已为 {} 生成 4 种截面方向假设；等待人工选择", weld_id);
            }
            Err(error) => {
                self.weld_frame_evidence.remove(weld_id);
                self.weld_frame_selections.remove(weld_id);
                self.status = format!("截面方向分析拒绝该接头：{error:?}");
            }
        }
        self.log(self.status.clone());
    }

    fn build_and_archive_reviewed_weld(&mut self, weld_id: &str, frame_index: usize) {
        if self.pending_load.is_some() {
            self.status = "模型仍在加载；请等待精确 B-Rep 恢复完成后再生成焊缝".into();
            self.log(self.status.clone());
            return;
        }
        let revision = match self.compute_current_weld_model_revision() {
            Ok(revision) => revision,
            Err(error) => {
                self.current_model_revision = None;
                self.weld_frame_evidence.clear();
                self.weld_frame_selections.clear();
                self.status = format!("无法确认当前模型版本，拒绝生成焊缝：{error}");
                self.log(self.status.clone());
                return;
            }
        };
        if self.current_model_revision.as_deref() != Some(revision.as_str()) {
            self.current_model_revision = Some(revision);
            self.weld_frame_evidence.clear();
            self.weld_frame_selections.clear();
            self.status = "模型/工程/B-Rep 版本已变化；方向证据已失效，请重新分析并选择截面方向".into();
            self.log(self.status.clone());
            return;
        }
        let Some(record) = self.weld_project.welds.iter().find(|weld| weld.id.0 == weld_id).cloned() else {
            self.status = format!("找不到焊缝记录：{weld_id}");
            self.log(self.status.clone());
            return;
        };
        if record.review_status != mycad_ship_weld::ReviewStatus::Accepted {
            self.status = "只有人工接受的焊缝才能进入实体建模".into();
            self.log(self.status.clone());
            return;
        }
        let Some(evidence) = self.weld_frame_evidence.get(weld_id) else {
            self.status = "尚无截面方向证据；请先分析方向候选".into();
            self.log(self.status.clone());
            return;
        };
        if self.weld_frame_selections.get(weld_id) != Some(&frame_index) {
            self.status = "尚未由用户明确选择该截面方向；拒绝生成实体".into();
            self.log(self.status.clone());
            return;
        }
        let Some(frame) = evidence.hypotheses.get(frame_index).copied() else {
            self.status = "截面方向索引无效".into();
            self.log(self.status.clone());
            return;
        };
        let indices_a = self.models.iter().enumerate()
            .filter(|(index, model)| member_id_for_model(model, *index, self.current_file.as_ref()) == record.member_a.0)
            .map(|(index, _)| index).collect::<Vec<_>>();
        let indices_b = record.member_b.as_ref().map(|member_b| self.models.iter().enumerate()
            .filter(|(index, model)| member_id_for_model(model, *index, self.current_file.as_ref()) == member_b.0)
            .map(|(index, _)| index).collect::<Vec<_>>()).unwrap_or_default();
        if indices_a.len() != 1 || indices_b.len() != 1 {
            self.status = format!("实体生成中止：母材定位不唯一（A={}，B={}）", indices_a.len(), indices_b.len());
            self.log(self.status.clone());
            return;
        }
        let (Some(parent_a), Some(parent_b)) = (
            self.models[indices_a[0]].solid.as_ref(),
            self.models[indices_b[0]].solid.as_ref(),
        ) else {
            self.status = "实体生成中止：母材 B-Rep 不完整".into();
            self.log(self.status.clone());
            return;
        };
        let Some(output_directory) = rfd::FileDialog::new().pick_folder() else { return; };
        let Some((_, revision_digest)) = revision.rsplit_once(':') else {
            self.status = "模型版本指纹格式无效；拒绝生成归档".into();
            self.log(self.status.clone());
            return;
        };
        if revision_digest.len() != 64
            || !revision_digest.bytes().all(|byte| byte.is_ascii_hexdigit()) {
            self.status = "模型版本 SHA-256 摘要格式无效；拒绝生成归档".into();
            self.log(self.status.clone());
            return;
        }
        let revision_suffix = &revision_digest[..16];
        let mut weld_id_hash = 0xcbf29ce484222325_u64;
        for byte in record.id.0.bytes() {
            weld_id_hash ^= byte as u64;
            weld_id_hash = weld_id_hash.wrapping_mul(0x100000001b3);
        }
        // Different manually selected sign hypotheses are distinct reviewed
        // geometry artifacts for the same weld/model revision.
        for direction in [frame.leg_a_direction, frame.leg_b_direction] {
            for component in direction {
                for byte in component.to_bits().to_le_bytes() {
                    weld_id_hash ^= byte as u64;
                    weld_id_hash = weld_id_hash.wrapping_mul(0x100000001b3);
                }
            }
        }
        let artifact_id = format!("weld-{weld_id_hash:016x}-{revision_suffix}");
        let Some(member_b) = record.member_b.as_ref() else {
            self.status = "实体生成中止：焊缝没有第二母材".into();
            self.log(self.status.clone());
            return;
        };
        match mycad_ship_weld::build_and_persist_reviewed_straight_fillet(
            &record, frame, &record.member_a, member_b,
            parent_a, parent_b, revision, artifact_id, output_directory, 1.0e-6,
        ) {
            Ok(result) => {
                self.status = format!(
                    "焊缝实体已归档：{}；保留体积 {:.3} mm³，碎片 {}。当前仅保存 B-Rep，尚未加入视口",
                    result.manifest_path.display(), result.retained_volume_mm3, result.fragment_count,
                );
            }
            Err(error) => self.status = format!("焊缝实体生成/归档失败：{error:?}"),
        }
        self.log(self.status.clone());
    }

    fn restore_weld_geometry_artifact(&mut self) {
        if self.pending_load.is_some() {
            self.status = "模型仍在加载；请等待精确 B-Rep 恢复完成后再加载焊缝实体".into();
            self.log(self.status.clone());
            return;
        }
        let revision = match self.compute_current_weld_model_revision() {
            Ok(revision) => revision,
            Err(error) => {
                self.current_model_revision = None;
                self.weld_frame_evidence.clear();
                self.weld_frame_selections.clear();
                self.status = format!("无法确认当前模型版本，拒绝恢复焊缝：{error}");
                self.log(self.status.clone());
                return;
            }
        };
        if self.current_model_revision.as_deref() != Some(revision.as_str()) {
            self.current_model_revision = Some(revision.clone());
            self.weld_frame_evidence.clear();
            self.weld_frame_selections.clear();
        }
        let Some(manifest_path) = rfd::FileDialog::new()
            .add_filter("MYcad 焊缝几何清单", &["json"])
            .pick_file() else { return; };
        let loaded = match mycad_ship_weld::load_weld_geometry_artifact(&manifest_path) {
            Ok(loaded) => loaded,
            Err(error) => {
                self.status = format!("焊缝几何清单/B-Rep 校验失败：{error:?}");
                self.log(self.status.clone());
                return;
            }
        };
        let metadata = &loaded.manifest;
        let Some(record) = self.weld_project.welds.iter().find(|weld| weld.id.0 == metadata.weld_id).cloned() else {
            self.status = format!("当前焊缝工程不存在归档记录：{}", metadata.weld_id);
            self.log(self.status.clone());
            return;
        };
        let Some(member_b) = record.member_b.as_ref() else {
            self.status = "归档对应的焊缝记录缺少第二母材".into();
            self.log(self.status.clone());
            return;
        };
        let expected_side = match &record.side {
            mycad_ship_weld::WeldSide::Arrow => Some("Arrow"),
            mycad_ship_weld::WeldSide::Other => Some("Other"),
            mycad_ship_weld::WeldSide::Both | mycad_ship_weld::WeldSide::NotSpecified => None,
        };
        let expected_leg_mm = match &record.size {
            mycad_ship_weld::WeldSize::FilletLeg { leg_mm } => Some(*leg_mm),
            _ => None,
        };
        if expected_side != Some(metadata.confirmed_side.as_str())
            || expected_leg_mm.is_none_or(|leg_mm| {
                !leg_mm.is_finite()
                    || (metadata.weld_leg_mm - leg_mm).abs() > leg_mm.max(1.0) * 1.0e-6
            })
        {
            self.status = "恢复中止：归档的焊接侧或焊脚尺寸与当前已审核焊缝记录不一致".into();
            self.log(self.status.clone());
            return;
        }
        let Some((_, revision_digest)) = revision.rsplit_once(':') else {
            self.status = "当前模型版本指纹格式无效，无法验证焊缝归档身份".into();
            self.log(self.status.clone());
            return;
        };
        if revision_digest.len() != 64
            || !revision_digest.bytes().all(|byte| byte.is_ascii_hexdigit())
        {
            self.status = "当前模型 SHA-256 摘要格式无效，无法验证焊缝归档身份".into();
            self.log(self.status.clone());
            return;
        }
        let mut expected_hash = 0xcbf29ce484222325_u64;
        for byte in record.id.0.bytes() {
            expected_hash ^= byte as u64;
            expected_hash = expected_hash.wrapping_mul(0x100000001b3);
        }
        for direction in [metadata.frame_leg_a_direction, metadata.frame_leg_b_direction] {
            for component in direction {
                for byte in component.to_bits().to_le_bytes() {
                    expected_hash ^= byte as u64;
                    expected_hash = expected_hash.wrapping_mul(0x100000001b3);
                }
            }
        }
        let expected_artifact_id = format!("weld-{expected_hash:016x}-{}", &revision_digest[..16]);
        if metadata.artifact_id != expected_artifact_id {
            self.status = "恢复中止：归档 ID 与当前焊缝、模型版本或已记录截面方向不匹配".into();
            self.log(self.status.clone());
            return;
        }
        let indices_a = self.models.iter().enumerate()
            .filter(|(index, model)| member_id_for_model(model, *index, self.current_file.as_ref()) == record.member_a.0)
            .map(|(index, _)| index).collect::<Vec<_>>();
        let indices_b = self.models.iter().enumerate()
            .filter(|(index, model)| member_id_for_model(model, *index, self.current_file.as_ref()) == member_b.0)
            .map(|(index, _)| index).collect::<Vec<_>>();
        if indices_a.len() != 1 || indices_b.len() != 1
            || self.models[indices_a[0]].solid.is_none()
            || self.models[indices_b[0]].solid.is_none() {
            self.status = "恢复中止：归档所引用的 A/B 母材未能唯一定位为精确 B-Rep".into();
            self.log(self.status.clone());
            return;
        }
        if let Err(error) = mycad_ship_weld::validate_loaded_weld_geometry_artifact_for_model(
            &loaded, &revision, &record.id.0, &record.member_a.0, &member_b.0,
        ) {
            self.status = format!("焊缝实体恢复被安全门禁拒绝：{error:?}");
            self.log(self.status.clone());
            return;
        }
        let artifact_id = loaded.manifest.artifact_id.clone();
        if self.models.iter().any(|model| model.hierarchy_keys.get(1) == Some(&artifact_id)) {
            self.status = format!("该焊缝归档已经在当前视口中：{artifact_id}");
            self.log(self.status.clone());
            return;
        }
        let weld_id = loaded.manifest.weld_id.clone();
        // Tessellate every fragment before mutating the live model/viewport state.
        let mut prepared = Vec::with_capacity(loaded.trimmed_fragments.len());
        for (fragment_index, solid) in loaded.trimmed_fragments.into_iter().enumerate() {
            match Solid::mesh(
                std::iter::once(&solid),
                cadrum::Tessellation { deflection_linear: 0.0008, deflection_angular: 0.15, relative_linear: true },
            ) {
                Ok(mesh) => prepared.push((fragment_index, solid, mesh)),
                Err(error) => {
                    self.status = format!("恢复的焊缝碎片网格生成失败：{error:?}；视口未作任何修改");
                    self.log(self.status.clone());
                    return;
                }
            }
        }
        let mut added = 0usize;
        for (fragment_index, solid, mesh) in prepared {
            while self.face_details_by_model.len() < self.models.len() {
                self.face_details_by_model.push(std::collections::HashMap::new());
            }
            let index = self.models.len();
            let bounds = solid.bounding_box();
            let volume = solid.volume();
            let area = solid.area();
            self.face_details_by_model.push(solid.iter_face().map(|face| (face.id(), FaceInfo {
                area: face.area(), center: face.center(),
            })).collect());
            self.model_vertex_cache.push(Self::build_model_vertices(&mesh, index, None, None, None));
            let triangles = mesh.indices.len() / 3;
            self.total_triangles += triangles;
            self.visible_triangles += triangles;
            self.meshes.push(mesh);
            self.dirty_models.push(true);
            self.gpu_dirty_models.push(true);
            self.models.push(ModelItem {
                hierarchy: vec!["Weld Beads".into(), format!("{weld_id} · fragment {}", fragment_index + 1)],
                hierarchy_keys: vec!["mycad-weld-artifact".into(), artifact_id.clone(), format!("fragment-{fragment_index}")],
                name: format!("{weld_id} · 焊缝碎片 {}", fragment_index + 1),
                solid: Some(solid),
                visible: true,
                bounds,
                volume,
                area,
            });
            added += 1;
        }
        self.visible_model_count = self.models.iter().filter(|model| model.visible).count();
        self.model_tree_cache = None;
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = format!("已恢复焊缝 {weld_id}：加入视口 {added} 个修剪后 B-Rep 碎片（名义未修剪实体不显示）");
        self.log(self.status.clone());
    }

    fn draw_weld_candidates(&mut self, ui: &mut egui::Ui) {
        ui.separator();
        ui.heading("焊接接头候选");
        ui.label(format!("候选数量：{}", self.weld_candidates.len()));
        ui.label(format!("OCCT 边-面路径（T/搭接）：{} 条 · 边-边对接路径：{} 条（全部待人工复核）", self.weld_path_evidence.len(), self.weld_edge_edge_evidence.len()));
        ui.horizontal(|ui| {
            if ui.button("打开焊缝工程").clicked() { self.open_weld_project_json(); }
            if ui.button("保存焊缝工程").clicked() { self.save_weld_project_json(); }
        });
        ui.horizontal(|ui| {
            if ui.button("刷新模型版本指纹").clicked() { self.refresh_weld_model_revision(); }
            if ui.button("打开报告归档").clicked() { self.open_weld_report_archive(); }
            if ui.button("保存报告归档").clicked() { self.save_weld_report_archive(); }
            if ui.button("恢复焊缝实体").clicked() { self.restore_weld_geometry_artifact(); }
        });
        if let Some(revision) = &self.current_model_revision {
            ui.label(format!("当前模型版本：{}…", &revision[..revision.len().min(52)]));
        } else {
            ui.colored_label(Color32::YELLOW, "模型版本指纹尚未生成；报告新鲜度未知");
        }
        ui.label(format!("生产报告历史：{} 条", self.weld_report_archive.entries.len()));
        if !self.weld_path_evidence.is_empty() {
            egui::ScrollArea::vertical().max_height(220.0).show(ui, |ui| {
                for (index, path) in self.weld_path_evidence.iter().enumerate() {
                    ui.collapsing(format!("边-面路径 {} · {:.1} mm · {:.1}°", index + 1, path.path_length_mm, path.dihedral_angle_deg), |ui| {
                        ui.label(format!("来源构件：{}", if path.source_is_solid_a { "候选 A" } else { "候选 B" }));
                        ui.label(format!("匹配采样：{} · 平均间距：{:.3} mm", path.matched_samples, path.mean_separation_mm));
                        ui.label(format!("路径点数：{}", path.path_points_mm.len()));
                        ui.label("拓扑 ID 仅作本次诊断，不作为持久工程引用");
                    });
                }
            });
        }
        if !self.weld_edge_edge_evidence.is_empty() {
            egui::CollapsingHeader::new(format!("边-边对接路径（{} 条）", self.weld_edge_edge_evidence.len()))
                .default_open(false).show(ui, |ui| {
                    for (index, path) in self.weld_edge_edge_evidence.iter().enumerate() {
                        ui.label(format!(
                            "路径 {} · {:.1} mm · 间隙 {:.3} mm · 平行偏差 {:.2}°",
                            index + 1, path.path_length_mm, path.edge_gap_mm, path.parallel_angle_deg
                        ));
                    }
                });
        }
        ui.horizontal(|ui| {
            ui.label(format!("工程记录：{} 条", self.weld_project.welds.len()));
            let accepted = self.weld_project.welds.iter().filter(|w| w.review_status == mycad_ship_weld::ReviewStatus::Accepted).count();
            ui.label(format!("已接受：{accepted}"));
        });
        if !self.weld_project.welds.is_empty() {
            ui.horizontal(|ui| {
                if ui.button("导出已审核焊缝 CSV").clicked() {
                    self.export_accepted_welds_csv();
                }
                if ui.button("校验工程").clicked() {
                    let issues = mycad_ship_weld::validate_project(&self.weld_project);
                    self.status = if issues.is_empty() {
                        "焊缝工程校验通过".into()
                    } else {
                        format!("焊缝工程校验发现 {} 个问题", issues.len())
                    };
                    self.log(self.status.clone());
                }
            });
            let mut changed = false;
            let mut analyze_frame_ids = Vec::new();
            let mut build_frame_requests = Vec::new();
            egui::ScrollArea::vertical().max_height(260.0).show(ui, |ui| {
                for weld in &mut self.weld_project.welds {
                    ui.group(|ui| {
                        ui.horizontal(|ui| {
                            ui.strong(format!("{} · {:.1} mm", weld.weld_number, weld.path.polyline_length_mm()));
                            ui.label(format!("{:?}", weld.review_status));
                        });
                        ui.label(format!("构件：{} ↔ {}", weld.member_a.0,
                            weld.member_b.as_ref().map(|m| m.0.as_str()).unwrap_or("-")));
                        ui.label(format!("路径点：{}", weld.path.points_mm.len()));
                        if ui.button("分析 B-Rep 截面方向（生成 4 个待选假设）").clicked() {
                            analyze_frame_ids.push(weld.id.0.clone());
                        }
                        if let Some(frame_evidence) = self.weld_frame_evidence.get(&weld.id.0).copied() {
                            ui.label(format!(
                                "方向证据：两平面夹角 {:.2}°；请选择截面方向，不会自动选取",
                                frame_evidence.included_angle_deg,
                            ));
                            let selected = self.weld_frame_selections.entry(weld.id.0.clone()).or_insert(usize::MAX);
                            let selection_label = if *selected < frame_evidence.hypotheses.len() {
                                format!("方向假设 {}", *selected + 1)
                            } else {
                                "请选择截面方向".to_string()
                            };
                            egui::ComboBox::from_id_salt(("weld-frame-hypothesis", &weld.id.0))
                                .selected_text(selection_label)
                                .show_ui(ui, |ui| {
                                    for index in 0..frame_evidence.hypotheses.len() {
                                        let frame = frame_evidence.hypotheses[index];
                                        let label = format!(
                                            "{} · A [{:.2},{:.2},{:.2}] · B [{:.2},{:.2},{:.2}]",
                                            index + 1,
                                            frame.leg_a_direction[0], frame.leg_a_direction[1], frame.leg_a_direction[2],
                                            frame.leg_b_direction[0], frame.leg_b_direction[1], frame.leg_b_direction[2],
                                        );
                                        ui.selectable_value(selected, index, label);
                                    }
                                });
                            if weld.review_status == mycad_ship_weld::ReviewStatus::Accepted {
                                if *selected < frame_evidence.hypotheses.len() {
                                    if ui.button("按所选方向生成并归档 B-Rep").clicked() {
                                        build_frame_requests.push((weld.id.0.clone(), *selected));
                                    }
                                } else {
                                    ui.label("必须先人工选择四种截面方向之一");
                                }
                            } else {
                                ui.label("实体建模门禁：必须先人工接受该焊缝");
                            }
                        }
                        let source_document = self.current_file.as_ref()
                            .map(|path| path.to_string_lossy().into_owned())
                            .unwrap_or_else(|| "unspecified-document".into());
                        let report_history = mycad_ship_weld::weld_production_report_history(
                            &self.weld_report_archive,
                            &self.weld_report_archive.archive_id,
                            &source_document,
                            &weld.id.0,
                        );
                        if let Some(revision) = self.current_model_revision.as_deref() {
                            if let Some((latest, freshness)) = mycad_ship_weld::latest_weld_production_report_freshness(
                                &self.weld_report_archive,
                                &self.weld_report_archive.archive_id,
                                &source_document,
                                &weld.id.0,
                                revision,
                            ) {
                                let label = match freshness {
                                    mycad_ship_weld::WeldProductionReportFreshness::Current => "报告版本：当前模型匹配",
                                    mycad_ship_weld::WeldProductionReportFreshness::StaleRequiresReview => "报告版本：已过期，必须重新审核",
                                };
                                ui.label(format!("{label} · 历史 {} 条 · 最新报告 {}", report_history.len(), latest.report.report_id));
                                ui.collapsing("查看生产报告审计明细", |ui| {
                                    ui.label(format!("报告编号：{}", latest.report.report_id));
                                    ui.label(format!("报告模型版本：{}", latest.report.model_revision));
                                    ui.label(format!("报告结论：{:?}", latest.report.status));
                                    if !latest.report.missing_required_audits.is_empty() {
                                        ui.colored_label(
                                            Color32::YELLOW,
                                            format!("缺失审计项：{:?}", latest.report.missing_required_audits),
                                        );
                                    }
                                    for audit in &latest.report.audits {
                                        ui.group(|ui| {
                                            ui.horizontal(|ui| {
                                                ui.strong(format!("{:?}", audit.kind));
                                                let status = match audit.status {
                                                    mycad_ship_weld::WeldAuditStatus::WithinConfiguredLimits => "限值内",
                                                    mycad_ship_weld::WeldAuditStatus::RequiresReview => "需要复核",
                                                };
                                                ui.label(status);
                                            });
                                            ui.small(format!("证据：{}", audit.evidence_ref));
                                            for (key, value) in &audit.metrics {
                                                ui.label(format!("{key}: {value:.6}"));
                                            }
                                            for finding in &audit.findings {
                                                ui.colored_label(Color32::YELLOW, finding);
                                            }
                                        });
                                    }
                                });
                            } else {
                                ui.label(format!("尚无生产报告 · 历史 {} 条", report_history.len()));
                            }
                        } else {
                            ui.colored_label(Color32::YELLOW, format!("报告新鲜度未知 · 历史 {} 条", report_history.len()));
                        }
                        let editable = matches!(&weld.review_status,
                            mycad_ship_weld::ReviewStatus::Pending | mycad_ship_weld::ReviewStatus::NeedsReview);
                        ui.add_enabled_ui(editable, |ui| {
                        ui.horizontal(|ui| {
                            ui.label("接头类型");
                            egui::ComboBox::from_id_salt(("weld-joint", &weld.id.0))
                                .selected_text(format!("{:?}", weld.joint_type))
                                .show_ui(ui, |ui| {
                                    for (kind, label) in [
                                        (mycad_ship_weld::JointType::Fillet, "角焊缝"),
                                        (mycad_ship_weld::JointType::Butt, "对接焊"),
                                        (mycad_ship_weld::JointType::Lap, "搭接焊"),
                                        (mycad_ship_weld::JointType::Tee, "T 型接头"),
                                        (mycad_ship_weld::JointType::Corner, "角接头"),
                                        (mycad_ship_weld::JointType::Plug, "塞焊"),
                                        (mycad_ship_weld::JointType::Slot, "槽焊"),
                                        (mycad_ship_weld::JointType::Saddle, "鞍形焊"),
                                        (mycad_ship_weld::JointType::Unknown, "未分类"),
                                    ] {
                                        if ui.selectable_value(&mut weld.joint_type, kind, label).changed() {
                                            changed = true;
                                        }
                                    }
                                });
                        });
                        ui.horizontal(|ui| {
                            ui.label("焊缝尺寸");
                            let mut set_fillet_size = false;
                            let mut set_throat_size = false;
                            match &mut weld.size {
                                mycad_ship_weld::WeldSize::FilletLeg { leg_mm } => {
                                    if ui.add(egui::DragValue::new(leg_mm).range(0.1..=100.0).speed(0.1).suffix(" mm")).changed() { changed = true; }
                                    ui.label("焊脚");
                                }
                                mycad_ship_weld::WeldSize::EffectiveThroat { throat_mm } => {
                                    if ui.add(egui::DragValue::new(throat_mm).range(0.1..=100.0).speed(0.1).suffix(" mm")).changed() { changed = true; }
                                    ui.label("有效厚度");
                                }
                                mycad_ship_weld::WeldSize::Groove { depth_mm } => {
                                    if let Some(depth) = depth_mm {
                                        if ui.add(egui::DragValue::new(depth).range(0.1..=200.0).speed(0.1).suffix(" mm")).changed() { changed = true; }
                                    } else if ui.button("设置坡口深度 6 mm").clicked() {
                                        *depth_mm = Some(6.0); changed = true;
                                    }
                                }
                                mycad_ship_weld::WeldSize::Unspecified => {
                                    set_fillet_size = ui.button("设为角焊脚 6 mm").clicked();
                                    set_throat_size = ui.button("设为有效厚度 4 mm").clicked();
                                }
                            }
                            if set_fillet_size {
                                weld.joint_type = mycad_ship_weld::JointType::Fillet;
                                weld.size = mycad_ship_weld::WeldSize::FilletLeg { leg_mm: 6.0 };
                                changed = true;
                            } else if set_throat_size {
                                weld.size = mycad_ship_weld::WeldSize::EffectiveThroat { throat_mm: 4.0 };
                                changed = true;
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.label("焊接侧");
                            egui::ComboBox::from_id_salt(("weld-side", &weld.id.0))
                                .selected_text(format!("{:?}", weld.side))
                                .show_ui(ui, |ui| {
                                    for (side, label) in [
                                        (mycad_ship_weld::WeldSide::Arrow, "箭头侧"),
                                        (mycad_ship_weld::WeldSide::Other, "另一侧"),
                                        (mycad_ship_weld::WeldSide::Both, "双侧"),
                                        (mycad_ship_weld::WeldSide::NotSpecified, "未指定"),
                                    ] {
                                        if ui.selectable_value(&mut weld.side, side, label).changed() { changed = true; }
                                    }
                                });
                        });
                        ui.horizontal(|ui| {
                            let mut intermittent = matches!(&weld.continuity, mycad_ship_weld::WeldContinuity::Intermittent { .. });
                            if ui.checkbox(&mut intermittent, "断续焊").changed() {
                                weld.continuity = if intermittent {
                                    mycad_ship_weld::WeldContinuity::Intermittent { segment_length_mm: 50.0, pitch_mm: 100.0 }
                                } else { mycad_ship_weld::WeldContinuity::Continuous };
                                changed = true;
                            }
                            if let mycad_ship_weld::WeldContinuity::Intermittent { segment_length_mm, pitch_mm } = &mut weld.continuity {
                                ui.label("段长/节距");
                                if ui.add(egui::DragValue::new(segment_length_mm).range(1.0..=1000.0).suffix(" mm")).changed() { changed = true; }
                                if ui.add(egui::DragValue::new(pitch_mm).range(1.0..=2000.0).suffix(" mm")).changed() { changed = true; }
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.label("焊接方法");
                            let mut process = weld.process.clone().unwrap_or_default();
                            if ui.add(egui::TextEdit::singleline(&mut process).desired_width(90.0).hint_text("FCAW / GMAW")).changed() {
                                weld.process = if process.trim().is_empty() { None } else { Some(process) };
                                changed = true;
                            }
                            ui.label("WPS");
                            let mut wps = weld.wps_id.clone().unwrap_or_default();
                            if ui.add(egui::TextEdit::singleline(&mut wps).desired_width(80.0).hint_text("WPS 编号")).changed() {
                                weld.wps_id = if wps.trim().is_empty() { None } else { Some(wps) };
                                changed = true;
                            }
                        });
                        ui.horizontal(|ui| {
                            let mut position = weld.position.clone().unwrap_or_default();
                            if ui.add(egui::TextEdit::singleline(&mut position).desired_width(80.0).hint_text("焊接位置")).changed() {
                                weld.position = if position.trim().is_empty() { None } else { Some(position) };
                                changed = true;
                            }
                            let mut quality = weld.quality_level.clone().unwrap_or_default();
                            if ui.add(egui::TextEdit::singleline(&mut quality).desired_width(80.0).hint_text("质量等级")).changed() {
                                weld.quality_level = if quality.trim().is_empty() { None } else { Some(quality) };
                                changed = true;
                            }
                        });
                        });
                        ui.horizontal(|ui| {
                            let review_open = matches!(&weld.review_status,
                                mycad_ship_weld::ReviewStatus::Pending | mycad_ship_weld::ReviewStatus::NeedsReview);
                            if ui.add_enabled(review_open, egui::Button::new("接受")).clicked() {
                                changed |= weld.transition_review_status(mycad_ship_weld::ReviewStatus::Accepted).is_ok();
                            }
                            if ui.add_enabled(review_open, egui::Button::new("驳回")).clicked() {
                                changed |= weld.transition_review_status(mycad_ship_weld::ReviewStatus::Rejected).is_ok();
                            }
                            if !review_open {
                                ui.label("审核终态已锁定");
                            }
                        });
                    });
                }
            });
            if changed {
                self.current_model_revision = None;
                self.weld_frame_evidence.clear();
                self.weld_frame_selections.clear();
                self.status = "焊缝审核状态已更新；模型/工程版本指纹和方向证据已失效，请刷新并重新分析".into();
                self.log(self.status.clone());
            }
            for weld_id in analyze_frame_ids {
                self.analyze_weld_frame(&weld_id);
            }
            for (weld_id, frame_index) in build_frame_requests {
                self.build_and_archive_reviewed_weld(&weld_id, frame_index);
            }
        }
        if self.weld_candidates.is_empty() {
            ui.label("尚无候选。请先打开包含多个构件的装配模型，再执行焊缝识别。");
            return;
        }
        egui::ScrollArea::vertical().max_height(300.0).show(ui, |ui| {
            for (index, candidate) in self.weld_candidates.iter().enumerate() {
                egui::CollapsingHeader::new(format!(
                    "{}. {} ↔ {}",
                    index + 1, candidate.member_a_name, candidate.member_b_name
                ))
                .id_salt(("weld-candidate", &candidate.member_a.0, &candidate.member_b.0))
                .show(ui, |ui| {
                    ui.label(format!("空间关系：{:?}", candidate.relation));
                    ui.label(format!("AABB 间距：{:.3} mm", candidate.aabb_gap_mm));
                    ui.label(format!("包围盒重叠：{:.3} / {:.3} / {:.3} mm",
                        candidate.overlap_mm[0], candidate.overlap_mm[1], candidate.overlap_mm[2]));
                    ui.label(format!("排序分值：{:.3}（不是概率）", candidate.score));
                    ui.label("接头类型：待精确几何分析");
                    ui.label("状态：待人工复核");
                });
            }
        });
    }

    fn compute_current_weld_model_revision(&self) -> Result<String, String> {
        let source_path = self.current_file.as_ref()
            .ok_or_else(|| "当前没有已加载的源模型".to_string())?;
        if self.pending_load.is_some() {
            return Err("模型仍在加载".into());
        }
        if self.models.is_empty() {
            return Err("当前模型没有可用于生产焊缝的实体".into());
        }
        // Production weld identity must include the exact in-memory OCCT
        // geometry, not only the source file. Refuse a revision if any displayed
        // component lacks its exact B-Rep; a mesh-only import is not sufficient.
        let source_models = self.models.iter().enumerate()
            .filter(|(_, model)| !model.hierarchy_keys.first()
                .is_some_and(|key| key == "mycad-weld-artifact"))
            .collect::<Vec<_>>();
        if source_models.is_empty() {
            return Err("当前没有源模型实体；不能仅用已恢复的焊缝实体建立模型指纹".into());
        }
        let solids = source_models.iter().map(|(_, model)| {
            model.solid.as_ref().ok_or_else(|| format!("构件 {} 缺少精确 B-Rep", model.name))
        }).collect::<Result<Vec<_>, _>>()?;
        let mut brep_bytes = Vec::new();
        Solid::write_brep(solids.into_iter(), &mut brep_bytes)
            .map_err(|error| format!("当前模型 B-Rep 指纹序列化失败：{error:?}"))?;
        if brep_bytes.is_empty() {
            return Err("当前模型 B-Rep 指纹为空".into());
        }
        // This identity intentionally changes when import/kernel/recognition
        // policy changes. The serialized B-Rep stream is appended as a separate
        // length-prefixed input by model_revision's component hashing.
        let mut geometry_configuration =
            b"mycad-import-geometry-config-v2;units=mm;brep=exact-in-memory;recognition=ship-weld-v2;cadrum-rev=d016cd6a0dfc99291c5f7bc795d01b93a03933ec;occt-adapter=loft-v1".to_vec();
        geometry_configuration.extend_from_slice(&(source_models.len() as u64).to_be_bytes());
        // Bind B-Rep order to the exact component identity/path used by the
        // weld member resolver. Geometry alone cannot detect a hierarchy remap.
        let mut append_identity = |bytes: &[u8]| {
            geometry_configuration.extend_from_slice(&(bytes.len() as u64).to_be_bytes());
            geometry_configuration.extend_from_slice(bytes);
        };
        for (index, model) in &source_models {
            append_identity(&(*index as u64).to_be_bytes());
            append_identity(source_document_for_model(model, self.current_file.as_ref()).as_bytes());
            append_identity(model.name.as_bytes());
            append_identity(&(model.hierarchy.len() as u64).to_be_bytes());
            for name in &model.hierarchy {
                append_identity(name.as_bytes());
            }
            append_identity(&(model.hierarchy_keys.len() as u64).to_be_bytes());
            for key in &model.hierarchy_keys {
                append_identity(key.as_bytes());
            }
        }
        drop(append_identity);
        geometry_configuration.extend_from_slice(&brep_bytes);
        mycad_ship_weld::compute_model_revision_from_file(
            &self.weld_project, source_path, &geometry_configuration,
        ).map_err(|error| format!("{error:?}"))
    }

    fn refresh_weld_model_revision(&mut self) {
        let Some(_) = self.current_file.as_ref() else {
            self.current_model_revision = None;
            self.weld_frame_evidence.clear();
            self.weld_frame_selections.clear();
            self.status = "当前没有已加载的源模型，无法生成生产报告版本指纹".into();
            self.log(self.status.clone());
            return;
        };
        match self.compute_current_weld_model_revision() {
            Ok(revision) => {
                let changed = self.current_model_revision.as_ref().is_some_and(|old| old != &revision);
                self.current_model_revision = Some(revision.clone());
                if changed {
                    self.weld_frame_evidence.clear();
                    self.weld_frame_selections.clear();
                }
                self.status = format!(
                    "模型修订指纹已更新：{}…{}{}",
                    &revision[..revision.len().min(36)],
                    if revision.len() > 36 { &revision[revision.len()-8..] } else { "" },
                    if changed { "（模型/工程内容已变化，方向证据失效，旧报告将标记过期）" } else { "" }
                );
                self.log(self.status.clone());
            }
            Err(error) => {
                self.current_model_revision = None;
                self.weld_frame_evidence.clear();
                self.weld_frame_selections.clear();
                self.status = format!("模型修订指纹生成失败：{error:?}");
                self.log(self.status.clone());
            }
        }
    }

    fn save_weld_report_archive(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .set_file_name("MYcad_weld_production_reports.json")
            .add_filter("焊缝生产报告归档", &["json"])
            .save_file()
        else { return; };
        match mycad_ship_weld::save_weld_production_report_archive_json(&self.weld_report_archive) {
            Ok(json) => match std::fs::write(&path, json) {
                Ok(()) => {
                    self.status = format!("焊缝生产报告归档已保存：{}（{} 条历史报告）", path.display(), self.weld_report_archive.entries.len());
                    self.log(self.status.clone());
                }
                Err(error) => {
                    self.status = format!("报告归档写入失败：{error}");
                    self.log(self.status.clone());
                }
            },
            Err(error) => {
                self.status = format!("报告归档校验失败：{error:?}");
                self.log(self.status.clone());
            }
        }
    }

    fn open_weld_report_archive(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("焊缝生产报告归档", &["json"])
            .pick_file()
        else { return; };
        match std::fs::read_to_string(&path)
            .map_err(|error| error.to_string())
            .and_then(|json| mycad_ship_weld::load_weld_production_report_archive_json(&json)
                .map_err(|error| format!("{error:?}")))
        {
            Ok(archive) => {
                let count = archive.entries.len();
                self.weld_report_archive = archive;
                self.status = format!("已载入 {count} 条焊缝生产报告历史：{}", path.display());
                self.log(self.status.clone());
            }
            Err(error) => {
                self.status = format!("报告归档载入失败：{error}");
                self.log(self.status.clone());
            }
        }
    }

    fn save_weld_project_json(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .set_file_name("MYcad_weld_project.json")
            .add_filter("MYcad 焊缝工程", &["json"])
            .save_file()
        else { return; };
        match mycad_ship_weld::save_project_json(&path, &self.weld_project) {
            Ok(()) => {
                self.status = format!("焊缝工程已保存：{}", path.display());
                self.log(self.status.clone());
            }
            Err(error) => {
                self.status = format!("焊缝工程保存失败：{error:?}");
                self.log(self.status.clone());
            }
        }
    }

    fn open_weld_project_json(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("MYcad 焊缝工程", &["json"])
            .pick_file()
        else { return; };
        match mycad_ship_weld::load_project_json(&path) {
            Ok(project) => {
                let weld_count = project.welds.len();
                let member_count = project.members.len();
                self.weld_project = project;
                self.current_model_revision = None;
                self.weld_frame_evidence.clear();
                self.weld_frame_selections.clear();
                self.weld_candidates.clear();
                self.weld_path_evidence.clear();
                self.status = format!("焊缝工程已载入：{member_count} 个构件，{weld_count} 条焊缝");
                self.log(self.status.clone());
            }
            Err(error) => {
                self.status = format!("焊缝工程载入失败：{error:?}");
                self.log(self.status.clone());
            }
        }
    }

    fn export_accepted_welds_csv(&mut self) {
        let csv = match mycad_ship_weld::accepted_welds_csv(&self.weld_project) {
            Ok(csv) => csv,
            Err(mycad_ship_weld::ProductionExportError::NoAcceptedWelds) => {
                self.status = "没有已审核通过的焊缝记录可导出".into();
                self.log(self.status.clone());
                return;
            }
            Err(mycad_ship_weld::ProductionExportError::InvalidProject(issues)) => {
                self.status = format!("导出中止：工程校验发现 {} 个问题", issues.len());
                self.log(self.status.clone());
                return;
            }
        };
        let Some(path) = rfd::FileDialog::new()
            .set_file_name("MYcad_accepted_welds.csv")
            .add_filter("CSV", &["csv"])
            .save_file()
        else { return; };
        match std::fs::write(&path, csv) {
            Ok(()) => {
                let count = self.weld_project.welds.iter()
                    .filter(|w| w.review_status == mycad_ship_weld::ReviewStatus::Accepted).count();
                self.status = format!("已导出 {count} 条已审核焊缝：{}", path.display());
                self.log(self.status.clone());
            }
            Err(error) => {
                self.status = format!("焊缝 CSV 导出失败：{error}");
                self.log(self.status.clone());
            }
        }
    }

    fn open_step(&mut self) {
        if self.pending_load.is_some() {
            self.status = "正在加载模型，请稍候".into();
            return;
        }
        let Some(path) = rfd::FileDialog::new()
            .add_filter("三维模型", &["step", "stp", "rvt", "rvm", "glb", "ipt", "iam", "sldprt", "sldasm"])
            .pick_file()
        else {
            return;
        };

        self.current_model_revision = None;
        self.weld_frame_evidence.clear();
        self.weld_frame_selections.clear();
        let extension = path.extension().and_then(|value| value.to_str()).unwrap_or("").to_ascii_lowercase();
        if extension == "rvt" || extension == "rvm" || extension == "glb" || extension == "ipt" || extension == "iam" || extension == "sldprt" || extension == "sldasm" {
            self.open_interchange(path);
            return;
        }

        let worker_path = path.clone();
        let (sender, receiver) = mpsc::channel();
        thread::Builder::new()
            .name("mycad-step-loader".into())
            .spawn(move || {
                const BATCH_SIZE: usize = 12;
                let started = Instant::now();
                let result = (|| -> Result<(), String> {
                    let mut file = File::open(&worker_path)
                        .map_err(|e| format!("文件打开失败：{e}"))?;
                    let phase_started = Instant::now();
                    let assembly = Solid::read_step_assembly(&mut file)
                        .map_err(|e| format!("STEP/XDE 解析失败：{e:?}"))?;
                    let step_parse = phase_started.elapsed();
                    if assembly.solids.is_empty() {
                        return Err("STEP 文件中没有可用实体".to_string());
                    }

                    // Convert XDE parent indices into stable display paths. Geometry
                    // stays per-solid, while repeated instances keep separate source nodes.
                    let document_name = worker_path.file_name()
                        .and_then(|name| name.to_str())
                        .unwrap_or("STEP 文档")
                        .to_string();
                    let mut solids = Vec::with_capacity(assembly.solids.len());
                    let mut metrics = Vec::with_capacity(assembly.solids.len());
                    for (solid_index, (node_index, solid)) in assembly.solids.into_iter().enumerate() {
                        let mut path_indices = Vec::new();
                        let mut current = Some(node_index);
                        while let Some(index) = current {
                            let node = assembly.nodes.get(index)
                                .ok_or_else(|| format!("STEP 装配树节点索引越界：{index}"))?;
                            path_indices.push(index);
                            current = node.parent;
                        }
                        path_indices.reverse();
                        let mut hierarchy = vec![document_name.clone()];
                        let mut hierarchy_keys = vec!["step-document".to_string()];
                        for index in path_indices {
                            let node = &assembly.nodes[index];
                            hierarchy.push(node.name.clone());
                            hierarchy_keys.push(format!("step-node:{index}"));
                        }
                        metrics.push(ModelMetrics {
                            hierarchy,
                            hierarchy_keys,
                            name: format!("几何 {:03}", solid_index + 1),
                            bounds: solid.bounding_box(),
                            volume: 0.0,
                            area: 0.0,
                        });
                        solids.push(solid);
                    }
                    sender.send(StepLoadMessage::Metadata {
                        metrics,
                        step_parse,
                    }).map_err(|_| "模型窗口已关闭，停止加载".to_string())?;

                    // Tessellate in small batches. The UI can render each completed
                    // batch while the worker continues processing the rest.
                    let mesh_started = Instant::now();
                    let mut batch_meshes = Vec::with_capacity(BATCH_SIZE);
                    let mut batch_vertices = Vec::with_capacity(BATCH_SIZE);
                    for (index, solid) in solids.iter().enumerate() {
                        let mesh = Solid::mesh(std::iter::once(solid), cadrum::Tessellation { deflection_linear: 0.0008, deflection_angular: 0.15, relative_linear: true })
                            .map_err(|e| format!("实体 {} 网格生成失败：{e:?}", index + 1))?;
                        let vertices = Self::build_model_vertices(&mesh, index, Some(0), None, None);
                        batch_meshes.push(mesh);
                        batch_vertices.push(vertices);
                        if batch_meshes.len() >= BATCH_SIZE {
                            sender.send(StepLoadMessage::MeshBatch {
                                meshes: std::mem::take(&mut batch_meshes),
                                model_vertices: std::mem::replace(
                                    &mut batch_vertices,
                                    Vec::with_capacity(BATCH_SIZE),
                                ),
                            }).map_err(|_| "模型窗口已关闭，停止加载".to_string())?;
                        }
                    }
                    if !batch_meshes.is_empty() {
                        sender.send(StepLoadMessage::MeshBatch {
                            meshes: batch_meshes,
                            model_vertices: batch_vertices,
                        }).map_err(|_| "模型窗口已关闭，停止加载".to_string())?;
                    }
                    let mesh_and_staging = mesh_started.elapsed();

                    // Face area/center queries are deferred until after the first
                    // geometry batches have been sent, so expensive topology detail
                    // extraction no longer blocks the first visible model.
                    let mut face_details_by_model = Vec::with_capacity(solids.len());
                    let mut volume_area = Vec::with_capacity(solids.len());
                    for solid in &solids {
                        face_details_by_model.push(solid.iter_face().map(|face| (face.id(), FaceInfo {
                            area: face.area(),
                            center: face.center(),
                        })).collect());
                        volume_area.push((solid.volume(), solid.area()));
                    }
                    sender.send(StepLoadMessage::FaceDetails {
                        details: face_details_by_model,
                        volume_area,
                    }).map_err(|_| "模型窗口已关闭，停止加载".to_string())?;

                    // BREP serialization is intentionally after the first visible
                    // geometry batches; it no longer delays first paint.
                    let phase_started = Instant::now();
                    let mut brep = Vec::new();
                    Solid::write_brep(solids.iter(), &mut brep)
                        .map_err(|e| format!("中间 BREP 生成失败：{e:?}"))?;
                    let brep_serialize = phase_started.elapsed();
                    sender.send(StepLoadMessage::Completed {
                        brep,
                        brep_serialize,
                        mesh_and_staging,
                        elapsed: started.elapsed(),
                    }).map_err(|_| "模型窗口已关闭，停止加载".to_string())?;
                    Ok(())
                })();
                if let Err(error) = result {
                    let _ = sender.send(StepLoadMessage::Failed(error));
                }
            })
            .expect("failed to start STEP loading thread");

        self.pending_load = Some(receiver);
        self.loading_path = Some(path.clone());
        self.loading_started = Some(Instant::now());
        self.status = format!("正在后台读取 STEP 并生成网格：{}", path.display());
        self.log(self.status.clone());
    }

    fn open_interchange(&mut self, path: PathBuf) {
        self.current_model_revision = None;
        self.weld_frame_evidence.clear();
        self.weld_frame_selections.clear();
        let worker_path = path.clone();
        let (sender, receiver) = mpsc::channel();
        thread::Builder::new()
            .name("mycad-interchange-loader".into())
            .spawn(move || {
                let started = Instant::now();
                let result = (|| -> Result<(String, Vec<ImportedModel>, Vec<String>), String> {
                    let extension = worker_path.extension().and_then(|value| value.to_str()).unwrap_or("").to_ascii_lowercase();
                    if extension == "ipt" || extension == "iam" || extension == "sldprt" || extension == "sldasm" {
                        let imported = mycad_import_cadmpeg::import_with_diagnostics(&worker_path)?;
                        Ok(("CADMPEG（Inventor/SolidWorks）".into(), imported.models, imported.diagnostics))
                    } else if extension == "rvm" {
                        mycad_import_rvm::import(&worker_path).map(|models| ("RVM".into(), models, Vec::new()))
                    } else if extension == "rvt" {
                        mycad_import_rvt::import(&worker_path).map(|models| ("RVT".into(), models, Vec::new()))
                    } else {
                        let glb = std::fs::read(&worker_path)
                            .map_err(|error| format!("GLB 文件读取失败：{error}"))?;
                        mycad_import_rvt::parse_gltf_models(&glb).map(|models| ("glTF/GLB".into(), models, Vec::new()))
                    }
                })();
                match result {
                    Ok((_, models, _)) if models.is_empty() => {
                        let _ = sender.send(StepLoadMessage::Failed("文件已解析，但没有可显示的三角网格。请检查文件内容或对应解析器的格式支持范围。".into()));
                    }
                    Ok((source_label, models, diagnostics)) => {
                        let _ = sender.send(StepLoadMessage::Imported { source_label, models, diagnostics, elapsed: started.elapsed() });
                    }
                    Err(error) => { let _ = sender.send(StepLoadMessage::Failed(error)); }
                }
            })
            .expect("failed to start interchange loading thread");

        self.pending_load = Some(receiver);
        self.loading_path = Some(path.clone());
        self.loading_started = Some(Instant::now());
        self.status = format!("正在后台读取并转换模型：{}", path.display());
        self.log(self.status.clone());
    }

    fn poll_step_load(&mut self, ctx: &egui::Context) {
        let Some(receiver) = self.pending_load.as_ref() else { return };
        match receiver.try_recv() {
            Ok(message) => {
                match message {
                    StepLoadMessage::Metadata { metrics, step_parse } => {
                        let count = metrics.len();
                        self.weld_candidates.clear();
                        self.models = metrics.into_iter().map(|metrics| ModelItem {
                            hierarchy: metrics.hierarchy,
                            hierarchy_keys: metrics.hierarchy_keys,
                            name: metrics.name,
                            solid: None,
                            visible: true,
                            bounds: metrics.bounds,
                            volume: metrics.volume,
                            area: metrics.area,
                        }).collect();
                        self.model_tree_cache = None;
                        self.meshes.clear();
                        self.model_vertex_cache.clear();
                        self.face_details_by_model = Vec::new();
                        self.source_brep = None;
                        self.dirty_models.clear();
                        self.gpu_dirty_models.clear();
                        self.total_triangles = 0;
                        self.visible_triangles = 0;
                        self.visible_model_count = count;
                        self.selected_model = Some(0);
                        self.selected_face = None;
                        self.selected_edge = None;
                        self.current_file = self.loading_path.clone();
                        self.fit_all();
                        self.status = format!("STEP 已解析，正在逐批生成网格：0 / {count}");
                        self.log(format!("STEP 解析完成：{count} 个实体，用时 {:.2}s；开始渐进式显示", step_parse.as_secs_f32()));
                    }
                    StepLoadMessage::MeshBatch { meshes, model_vertices } => {
                        let first_batch = self.meshes.is_empty();
                        let first_batch_elapsed = first_batch.then(|| {
                            self.loading_started.map(|started| started.elapsed())
                                .unwrap_or_default()
                        });
                        let batch_count = meshes.len();
                        let triangles: usize = meshes.iter().map(|mesh| mesh.indices.len() / 3).sum();
                        self.meshes.extend(meshes);
                        self.model_vertex_cache.extend(model_vertices);
                        self.dirty_models.extend(std::iter::repeat_n(false, batch_count));
                        self.gpu_dirty_models.extend(std::iter::repeat_n(true, batch_count));
                        self.total_triangles += triangles;
                        self.visible_triangles += triangles;
                        self.geometry_dirty = true;
                        self.render_dirty = true;
                        self.status = format!(
                            "渐进式加载：已显示 {} / {} 个实体（{} 个三角形）",
                            self.meshes.len(), self.models.len(), self.total_triangles
                        );
                        if let Some(elapsed) = first_batch_elapsed {
                            self.log(format!(
                                "首批几何已就绪：{} 个实体、{} 个三角形，等待 {:.2}s",
                                batch_count, triangles, elapsed.as_secs_f32()
                            ));
                        }
                        ctx.request_repaint();
                    }
                    StepLoadMessage::FaceDetails { details, volume_area } => {
                        self.face_details_by_model = details;
                        for (model, (volume, area)) in self.models.iter_mut().zip(volume_area) {
                            model.volume = volume;
                            model.area = area;
                        }
                    }
                    StepLoadMessage::Completed { brep, brep_serialize, mesh_and_staging, elapsed } => {
                        // Restore the exact OCCT solids from the worker's B-Rep stream.
                        // The viewport mesh is only a display cache; weld detection must
                        // operate on these original topological solids, never on triangles.
                        let restored = {
                            let mut cursor = Cursor::new(brep.as_slice());
                            Solid::read_brep(&mut cursor)
                        };
                        match restored {
                            Ok(solids) if solids.len() == self.models.len() => {
                                for (model, solid) in self.models.iter_mut().zip(solids) {
                                    model.solid = Some(solid);
                                }
                                self.source_brep = Some(Arc::new(brep));
                                let path = self.loading_path.take();
                                self.loading_started = None;
                                self.pending_load = None;
                                self.status = format!("STEP B-Rep 已恢复：{} 个独立 OCCT 实体", self.models.len());
                                self.log(format!(
                                    "STEP 渐进加载完成：{} 个实体 | 原始 B-Rep 已恢复并关联到构件 | 网格+顶点 {:.2}s | BREP 序列化 {:.2}s | 后台总计 {:.2}s | {}",
                                    self.models.len(),
                                    mesh_and_staging.as_secs_f32(),
                                    brep_serialize.as_secs_f32(),
                                    elapsed.as_secs_f32(),
                                    path.as_ref().map_or_else(|| "未知文件".into(), |p| p.display().to_string())
                                ));
                            }
                            Ok(solids) => {
                                self.source_brep = Some(Arc::new(brep));
                                self.status = format!(
                                    "STEP B-Rep 实体数量不匹配：模型 {} 个，恢复 {} 个；为防止错误关联，已禁用焊缝精确识别",
                                    self.models.len(), solids.len()
                                );
                                self.log(self.status.clone());
                            }
                            Err(error) => {
                                self.source_brep = Some(Arc::new(brep));
                                self.status = format!("STEP B-Rep 恢复失败，不能执行精确焊缝识别：{error:?}");
                                self.log(self.status.clone());
                            }
                        }
                    }
                    StepLoadMessage::Imported { source_label, models, mut diagnostics, elapsed } => {
                        let mut imported_models = Vec::with_capacity(models.len());
                        let mut meshes = Vec::with_capacity(models.len());
                        let mut vertex_cache = Vec::with_capacity(models.len());
                        let mut total_triangles = 0usize;
                        let mut exact_brep_count = 0usize;
                        for (index, imported) in models.into_iter().enumerate() {
                            total_triangles += imported.mesh.indices.len() / 3;
                            vertex_cache.push(Self::build_model_vertices(&imported.mesh, index, None, None, None));

                            let mut solid = None;
                            if let Some(bytes) = imported.brep.as_deref() {
                                match Solid::read_brep(&mut Cursor::new(bytes)) {
                                    Ok(mut solids) if solids.len() == 1 => {
                                        solid = solids.pop();
                                    }
                                    Ok(solids) => diagnostics.push(format!(
                                        "{} / {}：B-Rep 应为单实体，实际恢复 {} 个实体，未关联到构件",
                                        source_label, imported.name, solids.len()
                                    )),
                                    Err(error) => diagnostics.push(format!(
                                        "{} / {}：B-Rep 反序列化失败：{error:?}",
                                        source_label, imported.name
                                    )),
                                }
                            }
                            if let Some(error) = imported.brep_error.as_ref() {
                                diagnostics.push(format!("{} / {}：精确 B-Rep 未生成：{error}", source_label, imported.name));
                            }
                            if solid.is_some() {
                                exact_brep_count += 1;
                            }
                            let volume = solid.as_ref().map(|value| value.volume()).unwrap_or(0.0);
                            let area = solid.as_ref().map(|value| value.area()).unwrap_or(0.0);
                            imported_models.push(ModelItem {
                                hierarchy: imported.hierarchy,
                                hierarchy_keys: imported.hierarchy_keys,
                                name: imported.name,
                                solid,
                                visible: true,
                                bounds: imported.bounds,
                                volume,
                                area,
                            });
                            meshes.push(imported.mesh);
                        }
                        self.weld_candidates.clear();
                        self.models = imported_models;
                        self.model_tree_cache = None;
                        self.meshes = meshes;
                        self.model_vertex_cache = vertex_cache;
                        self.face_details_by_model.clear();
                        self.source_brep = None;
                        self.dirty_models = vec![false; self.meshes.len()];
                        self.gpu_dirty_models = vec![true; self.meshes.len()];
                        self.total_triangles = total_triangles;
                        self.visible_triangles = total_triangles;
                        self.visible_model_count = self.models.len();
                        self.selected_model = (!self.models.is_empty()).then_some(0);
                        self.selected_face = None;
                        self.selected_edge = None;
                        self.current_file = self.loading_path.clone();
                        self.fit_all();
                        let path = self.loading_path.take();
                        self.loading_started = None;
                        self.pending_load = None;
                        self.status = format!("{source_label} 模型载入完成：{} 个网格 / {} 个三角形 / {} 个精确 B-Rep 实体", self.models.len(), self.total_triangles, exact_brep_count);
                        self.log(format!("{source_label} 模型载入完成：{} 个网格、{} 个三角形、{} 个精确 B-Rep 实体，用时 {:.2}s | {}", self.models.len(), self.total_triangles, exact_brep_count, elapsed.as_secs_f32(), path.as_ref().map_or_else(|| "未知文件".into(), |value| value.display().to_string())));
                        if !diagnostics.is_empty() {
                            self.log(format!("{source_label} 导入诊断：{} 条（当前几何已加载；请留意未转移的语义或几何分支）", diagnostics.len()));
                            for diagnostic in diagnostics.iter().take(16) {
                                self.log(format!("  {diagnostic}"));
                            }
                            if diagnostics.len() > 16 {
                                self.log(format!("  另有 {} 条诊断未展开", diagnostics.len() - 16));
                            }
                        }
                        ctx.request_repaint();
                    }
                    StepLoadMessage::Failed(error) => {
                        self.loading_path = None;
                        self.loading_started = None;
                        self.pending_load = None;
                        self.status = error.clone();
                        self.log(error);
                    }
                }
                if self.pending_load.is_some() {
                    ctx.request_repaint_after(Duration::from_millis(16));
                }
            }
            Err(mpsc::TryRecvError::Empty) => {
                if let Some(started) = self.loading_started {
                    let elapsed = started.elapsed().as_secs_f32();
                    self.status = format!("后台渐进加载中… {:.1}s", elapsed);
                }
                ctx.request_repaint_after(Duration::from_millis(50));
            }
            Err(mpsc::TryRecvError::Disconnected) => {
                self.pending_load = None;
                self.loading_path = None;
                self.loading_started = None;
                self.status = "模型加载线程异常退出".into();
                self.log(self.status.clone());
            }
        }
    }

    fn save_step(&mut self) {
        if let Some(path) = self.current_file.clone() {
            self.write_step(path);
        } else {
            self.save_step_as();
        }
    }

    fn save_step_as(&mut self) {
        if self.models.is_empty() {
            self.status = "没有可保存的模型".into();
            return;
        }
        let Some(path) = rfd::FileDialog::new()
            .add_filter("STEP 模型", &["step", "stp"])
            .set_file_name("model.step")
            .save_file()
        else {
            return;
        };
        self.write_step(path);
    }

    fn write_step(&mut self, path: PathBuf) {
        if self.pending_load.is_some() {
            self.status = "模型仍在加载，请等待加载完成后再保存".into();
            return;
        }
        if self.source_brep.is_none()
            && !self.models.is_empty()
            && self.models.iter().all(|model| model.solid.is_none())
        {
            self.status = "当前模型未完成内核几何恢复，不能保存；请重新打开原始 STEP 文件".into();
            return;
        }
        let source_brep = self.source_brep.clone();
        let fallback_solids: Vec<Solid> = self.models.iter()
            .filter_map(|item| item.solid.as_ref().cloned())
            .collect();
        let result = File::create(&path)
            .map_err(|e| format!("无法创建文件：{e}"))
            .and_then(|mut file| {
                let restored = if let Some(brep) = source_brep {
                    let mut cursor = Cursor::new(brep.as_slice());
                    Solid::read_brep(&mut cursor)
                        .map_err(|e| format!("保存前恢复 BREP 失败：{e:?}"))?
                } else {
                    fallback_solids
                };
                Solid::write_step(restored.iter(), &mut file)
                    .map_err(|e| format!("STEP 写入失败：{e:?}"))
            });
        match result {
            Ok(()) => {
                self.current_file = Some(path.clone());
                self.status = format!("保存成功：{}", path.display());
                self.log(self.status.clone());
            }
            Err(error) => {
                self.status = error.clone();
                self.log(error);
            }
        }
    }

    fn model_bounds(&self) -> Option<(DVec3, DVec3)> {
        let mut min = DVec3::splat(f64::INFINITY);
        let mut max = DVec3::splat(f64::NEG_INFINITY);
        for model in self.models.iter().filter(|model| model.visible) {
            min = min.min(model.bounds[0]);
            max = max.max(model.bounds[1]);
        }
        if min.is_finite() && max.is_finite() {
            Some((min, max))
        } else {
            None
        }
    }

    fn fit_all(&mut self) {
        if let Some((min, max)) = self.model_bounds() {
            self.camera.target = (min + max) * 0.5;
            self.camera.distance = (max - min).length().max(1.0) * 2.6;
        } else {
            self.camera = Camera::default();
        }
        self.grid_dirty = true;
        self.geometry_dirty = true;
        self.render_dirty = true;
    }

    fn fit_selected(&mut self) {
        let Some(index) = self.selected_model else { return; };
        let Some(item) = self.models.get(index).filter(|item| item.visible) else { return; };
        let [min, max] = item.bounds;
        self.camera.target = (min + max) * 0.5;
        self.camera.distance = (max - min).length().max(1.0) * 2.6;
        self.grid_dirty = true;
        self.geometry_dirty = true;
        self.render_dirty = true;
    }

    fn set_standard_view(&mut self, view: &str) {
        match view {
            "Top" => {
                self.camera.yaw = 0.0;
                self.camera.pitch = FRAC_PI_2 - 0.001;
            }
            "Bottom" => {
                self.camera.yaw = 0.0;
                self.camera.pitch = -FRAC_PI_2 + 0.001;
            }
            "Front" => {
                self.camera.yaw = FRAC_PI_2;
                self.camera.pitch = 0.0;
            }
            "Back" => {
                self.camera.yaw = -FRAC_PI_2;
                self.camera.pitch = 0.0;
            }
            "Left" => {
                self.camera.yaw = PI;
                self.camera.pitch = 0.0;
            }
            "Right" => {
                self.camera.yaw = 0.0;
                self.camera.pitch = 0.0;
            }
            _ => {
                self.camera.yaw = 0.78;
                self.camera.pitch = 0.55;
            }
        }
        self.render_dirty = true;
    }

    fn make_vertex(point: DVec3, color: [f32; 4]) -> GpuVertex {
        GpuVertex {
            world_position: [point.x as f32, point.y as f32, point.z as f32, 1.0],
            color,
            normal: [0.0; 4],
        }
    }

    fn make_surface_vertex(point: DVec3, color: [f32; 4], normal: DVec3) -> GpuVertex {
        GpuVertex {
            world_position: [point.x as f32, point.y as f32, point.z as f32, 1.0],
            color,
            normal: [normal.x as f32, normal.y as f32, normal.z as f32, 0.0],
        }
    }

    fn build_model_vertices(
        mesh: &Mesh,
        model_index: usize,
        selected_model: Option<usize>,
        selected_face: Option<u64>,
        selected_edge: Option<usize>,
    ) -> (Vec<GpuVertex>, Vec<GpuVertex>) {
        let mut triangles = Vec::<GpuVertex>::with_capacity(mesh.indices.len());
        let mut lines = Vec::<GpuVertex>::with_capacity(mesh.edges.len().saturating_mul(2));
        for triangle in 0..(mesh.indices.len() / 3) {
            let i0 = mesh.indices[triangle * 3];
            let i1 = mesh.indices[triangle * 3 + 1];
            let i2 = mesh.indices[triangle * 3 + 2];
            let face_id = mesh.face_ids.get(triangle).copied().unwrap_or(0);
            let fallback_normal = (mesh.vertices[i1] - mesh.vertices[i0])
                .cross(mesh.vertices[i2] - mesh.vertices[i0])
                .normalize_or_zero();
            let mut color = mesh.colormap.get(&face_id)
                .map(|c| c.to_linear()).unwrap_or([0.78, 0.81, 0.86]);
            if selected_model == Some(model_index) && selected_face == Some(face_id) {
                color = [1.0, 0.58, 0.12];
            }
            let normal_at = |index: usize| {
                mesh.normals.get(index).copied()
                    .filter(|normal| normal.is_finite() && normal.length_squared() > 1.0e-12)
                    .unwrap_or(fallback_normal)
                    .normalize_or_zero()
            };
            triangles.extend_from_slice(&[
                Self::make_surface_vertex(mesh.vertices[i0], [color[0], color[1], color[2], 1.0], normal_at(i0)),
                Self::make_surface_vertex(mesh.vertices[i1], [color[0], color[1], color[2], 1.0], normal_at(i1)),
                Self::make_surface_vertex(mesh.vertices[i2], [color[0], color[1], color[2], 1.0], normal_at(i2)),
            ]);
        }
        let mut previous: Option<DVec3> = None;
        let mut edge_index = 0usize;
        for point in &mesh.edges {
            if !point.is_finite() {
                previous = None;
                continue;
            }
            if let Some(last) = previous {
                let edge_color = if selected_model == Some(model_index) && selected_edge == Some(edge_index) {
                    [1.0, 0.48, 0.08, 1.0]
                } else {
                    [0.12, 0.14, 0.18, 1.0]
                };
                lines.push(Self::make_vertex(last, edge_color));
                lines.push(Self::make_vertex(*point, edge_color));
                edge_index += 1;
            }
            previous = Some(*point);
        }
        (triangles, lines)
    }

    fn update_camera_uniform(&self, aspect: f32) {
        let radius = self.model_bounds()
            .map(|(min, max)| (max - min).length() * 0.5)
            .unwrap_or(100.0)
            .max(1.0);
        let (view_projection, _) = self.camera.matrices(aspect as f64, radius);
        let columns = view_projection.to_cols_array();
        let camera_position = self.camera.target + self.camera.direction() * self.camera.distance;
        let uniform = CameraUniform {
            view_projection: std::array::from_fn(|column| {
                std::array::from_fn(|row| columns[column * 4 + row] as f32)
            }),
            camera_position: [camera_position.x as f32, camera_position.y as f32, camera_position.z as f32, 1.0],
        };
        self.gpu_queue.write_buffer(
            &self.gpu_buffers.lock().expect("GPU buffers poisoned").camera_buffer,
            0,
            bytemuck::bytes_of(&uniform),
        );
    }

    fn rebuild_gpu_scene(&mut self, rect: Rect) {
        let aspect = (rect.width() / rect.height().max(1.0)).max(0.01);
        self.update_camera_uniform(aspect);

        if !self.geometry_dirty {
            self.render_dirty = false;
            self.last_aspect = aspect;
            return;
        }

        if self.model_vertex_cache.len() != self.meshes.len() {
            self.model_vertex_cache = vec![(Vec::new(), Vec::new()); self.meshes.len()];
            self.dirty_models = vec![true; self.meshes.len()];
            self.gpu_dirty_models = vec![true; self.meshes.len()];
        }
        if self.dirty_models.len() != self.meshes.len() {
            self.dirty_models = vec![true; self.meshes.len()];
        }
        if self.gpu_dirty_models.len() != self.meshes.len() {
            self.gpu_dirty_models = vec![true; self.meshes.len()];
        }

        for model_index in 0..self.meshes.len() {
            if !self.dirty_models[model_index] {
                continue;
            }
            let mesh = &self.meshes[model_index];
            self.model_vertex_cache[model_index] = if self.models.get(model_index).is_some_and(|model| model.visible) {
                Self::build_model_vertices(mesh, model_index, self.selected_model, self.selected_face, self.selected_edge)
            } else {
                (Vec::new(), Vec::new())
            };
        }

        let mut grid_lines = Vec::<GpuVertex>::new();
        if self.grid_dirty && self.show_grid {
            if let Some((min, max)) = self.model_bounds() {
                let span = (max - min).length().max(10.0);
                let step = nice_grid_step(span / 12.0);
                let half = span.max(100.0);
                let z = min.z - span * 0.002;
                let start_x = (self.camera.target.x - half / 2.0) / step;
                let start_y = (self.camera.target.y - half / 2.0) / step;
                let end_x = (self.camera.target.x + half / 2.0) / step;
                let end_y = (self.camera.target.y + half / 2.0) / step;
                let x0 = start_x.floor() as i64;
                let x1 = end_x.ceil() as i64;
                let y0 = start_y.floor() as i64;
                let y1 = end_y.ceil() as i64;
                let grid_color = [0.16, 0.19, 0.23, 0.8];
                for i in x0..=x1 {
                    let x = i as f64 * step;
                    for (a, b) in [
                        (DVec3::new(x, self.camera.target.y - half, z), DVec3::new(x, self.camera.target.y + half, z)),
                    ] {
                        if let (Some(a), Some(b)) = (
                            Some(Self::make_vertex(a, grid_color)),
                            Some(Self::make_vertex(b, grid_color)),
                        ) {
                            grid_lines.push(a);
                            grid_lines.push(b);
                        }
                    }
                }
                for i in y0..=y1 {
                    let y = i as f64 * step;
                    let a = DVec3::new(self.camera.target.x - half, y, z);
                    let b = DVec3::new(self.camera.target.x + half, y, z);
                    if let (Some(a), Some(b)) = (
                        Some(Self::make_vertex(a, grid_color)),
                        Some(Self::make_vertex(b, grid_color)),
                    ) {
                        grid_lines.push(a);
                        grid_lines.push(b);
                    }
                }
                let axis_len = half;
                for (axis, color) in [
                    (DVec3::X, [0.75, 0.22, 0.20, 1.0]),
                    (DVec3::Y, [0.20, 0.72, 0.35, 1.0]),
                ] {
                    let a = self.camera.target - axis * axis_len;
                    let b = self.camera.target + axis * axis_len;
                    if let (Some(a), Some(b)) = (
                        Some(Self::make_vertex(a, color)),
                        Some(Self::make_vertex(b, color)),
                    ) {
                        grid_lines.push(a);
                        grid_lines.push(b);
                    }
                }
            }
        }

        let Ok(mut buffers) = self.gpu_buffers.lock() else {
            self.status = "GPU 缓冲区锁定失败，等待下一帧重试".into();
            self.render_dirty = true;
            return;
        };
        let grid_update = self.grid_dirty.then_some(grid_lines.as_slice());
        let uploads_remaining = buffers.update(
            &self.gpu_device,
            &self.gpu_queue,
            &self.model_vertex_cache,
            &mut self.gpu_dirty_models,
            grid_update,
        );
        self.dirty_models.fill(false);
        self.grid_dirty = false;
        self.geometry_dirty = uploads_remaining;
        self.render_dirty = uploads_remaining;
        self.last_aspect = aspect;
    }

    fn pick_face(&self, rect: Rect, screen_pos: Pos2) -> Option<u64> {
        let model_index = self.selected_model?;
        let model = self.models.get(model_index)?;
        if !model.visible { return None; }
        let mesh = self.meshes.get(model_index)?;
        let aspect = (rect.width() / rect.height().max(1.0)).max(0.01);
        let radius = self
            .model_bounds()
            .map(|(min, max)| (max - min).length() * 0.5)
            .unwrap_or(100.0)
            .max(1.0);
        let (view_projection, _) = self.camera.matrices(aspect as f64, radius);
        let inverse = view_projection.inverse();
        let x = ((screen_pos.x - rect.left()) / rect.width()) * 2.0 - 1.0;
        let y = 1.0 - ((screen_pos.y - rect.top()) / rect.height()) * 2.0;
        let near = inverse * cadrum::glam::DVec4::new(x as f64, y as f64, 0.0, 1.0);
        let far = inverse * cadrum::glam::DVec4::new(x as f64, y as f64, 1.0, 1.0);
        let origin = near.truncate() / near.w;
        let direction = (far.truncate() / far.w - origin).normalize();
        // Reject clicks outside the selected solid's bounds before testing every
        // triangle. This makes miss-clicks on dense STEP meshes much cheaper.
        if !ray_intersects_aabb(origin, direction, model.bounds[0], model.bounds[1]) {
            return None;
        }
        let mut nearest = f64::INFINITY;
        let mut selected = None;
        for tri in 0..mesh.indices.len() / 3 {
            let a = mesh.vertices[mesh.indices[tri * 3]];
            let b = mesh.vertices[mesh.indices[tri * 3 + 1]];
            let c = mesh.vertices[mesh.indices[tri * 3 + 2]];
            if let Some(distance) = ray_triangle(origin, direction, a, b, c) {
                if distance < nearest {
                    nearest = distance;
                    selected = mesh.face_ids.get(tri).copied();
                }
            }
        }
        selected
    }

    fn pick_edge(&self, rect: Rect, screen_pos: Pos2) -> Option<usize> {
        let model_index = self.selected_model?;
        if !self.models.get(model_index)?.visible { return None; }
        let mesh = self.meshes.get(model_index)?;
        let aspect = (rect.width() / rect.height().max(1.0)).max(0.01);
        let radius = self.model_bounds()
            .map(|(min, max)| (max - min).length() * 0.5)
            .unwrap_or(100.0).max(1.0);
        let (matrix, _) = self.camera.matrices(aspect as f64, radius);
        let project = |p: DVec3| -> Option<Pos2> {
            let clip = matrix * p.extend(1.0);
            if clip.w <= 1.0e-6 { return None; }
            let ndc = clip / clip.w;
            if ndc.z < 0.0 || ndc.z > 1.0 { return None; }
            Some(Pos2::new(
                rect.left() + ((ndc.x as f32 + 1.0) * 0.5) * rect.width(),
                rect.top() + ((1.0 - ndc.y as f32) * 0.5) * rect.height(),
            ))
        };
        let mut previous: Option<DVec3> = None;
        let mut edge_index = 0usize;
        let mut nearest = 9.0f32;
        let mut selected = None;
        for point in &mesh.edges {
            if !point.is_finite() { previous = None; continue; }
            if let Some(last) = previous {
                if let (Some(a), Some(b)) = (project(last), project(*point)) {
                    let segment = b - a;
                    let length_sq = segment.length_sq();
                    let t = if length_sq > 1.0e-6 {
                        ((screen_pos - a).dot(segment) / length_sq).clamp(0.0, 1.0)
                    } else { 0.0 };
                    let distance = screen_pos.distance(a + segment * t);
                    if distance < nearest {
                        nearest = distance;
                        selected = Some(edge_index);
                    }
                }
                edge_index += 1;
            }
            previous = Some(*point);
        }
        selected
    }

    fn draw_viewport(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.strong("三维视口");
            ui.separator();
            ui.label(format!("三角面 {} / {}", self.visible_triangles, self.total_triangles));
            for (label, view) in [
                ("等轴测", "Iso"),
                ("顶视", "Top"),
                ("前视", "Front"),
                ("右视", "Right"),
                ("左视", "Left"),
                ("底视", "Bottom"),
            ] {
                if ui.small_button(label).clicked() {
                    self.set_standard_view(view);
                }
            }
            if ui.small_button("适合窗口").clicked() {
                self.fit_all();
            }
            if ui.small_button("定位所选").clicked() {
                self.fit_selected();
            }
            ui.separator();
            if ui.selectable_label(self.camera.orthographic, "正交").clicked() {
                self.camera.orthographic = true;
                self.render_dirty = true;
            }
            if ui.selectable_label(!self.camera.orthographic, "透视").clicked() {
                self.camera.orthographic = false;
                self.render_dirty = true;
            }
            ui.separator();
            for (label, mode) in [
                ("平滑着色", DisplayMode::Shaded),
                ("带边着色", DisplayMode::ShadedWithEdges),
                ("线框", DisplayMode::Wireframe),
            ] {
                if ui.selectable_label(self.display_mode == mode, label).clicked() {
                    self.display_mode = mode;
                    self.render_dirty = true;
                }
            }
            if ui.checkbox(&mut self.show_grid, "网格").changed() {
                self.grid_dirty = true;
                self.geometry_dirty = true;
                self.render_dirty = true;
            }
            if ui.selectable_label(self.edge_selection_mode, "边选择").clicked() {
                self.edge_selection_mode = !self.edge_selection_mode;
                self.selected_face = None;
                self.selected_edge = None;
                if let Some(index) = self.selected_model { self.mark_model_dirty(index); }
                self.geometry_dirty = true;
                self.render_dirty = true;
            }
            if ui.button("清除选择").clicked() {
                self.selected_face = None;
                self.selected_edge = None;
                if let Some(index) = self.selected_model { self.mark_model_dirty(index); }
                self.geometry_dirty = true;
                self.render_dirty = true;
            }
        });
        ui.separator();

        let available = ui.available_size().max(Vec2::splat(80.0));
        let (rect, response) = ui.allocate_exact_size(available, Sense::click_and_drag());
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 2.0, Color32::from_rgb(23, 27, 33));

        let aspect = rect.width() / rect.height().max(1.0);
        if self.render_dirty || (aspect - self.last_aspect).abs() > 0.002 {
            self.rebuild_gpu_scene(rect);
            if self.render_dirty {
                ui.ctx().request_repaint();
            }
        }

        painter.add(egui::Shape::Callback(Callback::new_paint_callback(
            rect,
            ViewportCallback {
                buffers: self.gpu_buffers.clone(),
                display_mode: self.display_mode,
            },
        )));

        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 0.0 {
                self.camera.distance = (self.camera.distance * (-scroll as f64 * 0.0015).exp())
                    .clamp(0.01, 1.0e12);
                self.render_dirty = true;
            }
        }

        if response.dragged_by(egui::PointerButton::Primary) {
            let delta = response.drag_delta();
            self.camera.yaw -= delta.x as f64 * 0.008;
            self.camera.pitch =
                (self.camera.pitch + delta.y as f64 * 0.008).clamp(-1.565, 1.565);
            self.render_dirty = true;
        }

        if response.dragged_by(egui::PointerButton::Secondary)
            || (response.dragged() && ui.input(|i| i.pointer.button_down(egui::PointerButton::Middle)))
        {
            let delta = response.drag_delta();
            let direction = self.camera.direction();
            let world_up = if direction.dot(DVec3::Z).abs() > 0.985 {
                DVec3::Y
            } else {
                DVec3::Z
            };
            let right = direction.cross(world_up).normalize_or_zero();
            let up = right.cross(direction).normalize_or_zero();
            let scale = self.camera.distance / rect.height().max(1.0) as f64 * 1.7;
            self.camera.target += right * (-delta.x as f64 * scale) + up * (delta.y as f64 * scale);
            self.grid_dirty = true;
            self.geometry_dirty = true;
            self.render_dirty = true;
        }

        if response.clicked_by(egui::PointerButton::Primary) {
            if let Some(pos) = response.interact_pointer_pos() {
                if self.edge_selection_mode {
                    self.selected_edge = self.pick_edge(rect, pos);
                    self.selected_face = None;
                    self.status = self.selected_edge
                        .map(|edge| format!("已选择 Edge #{edge}"))
                        .unwrap_or_else(|| "未选中拓扑边".into());
                } else {
                    self.selected_face = self.pick_face(rect, pos);
                    self.selected_edge = None;
                    self.status = self.selected_face
                        .map(|face| format!("已选择 Face #{face}"))
                        .unwrap_or_else(|| "未选中拓扑面".into());
                }
                if let Some(index) = self.selected_model { self.mark_model_dirty(index); }
                self.geometry_dirty = true;
                self.render_dirty = true;
            }
        }

        painter.text(
            rect.left_top() + Vec2::new(12.0, 10.0),
            egui::Align2::LEFT_TOP,
            "LMB: Orbit   RMB/MMB: Pan   Wheel: Zoom",
            egui::FontId::monospace(11.0),
            Color32::from_gray(145),
        );
    }

    fn draw_properties(&self, ui: &mut egui::Ui) {
        ui.heading("属性");
        ui.separator();
        if let Some(index) = self.selected_model.filter(|i| *i < self.models.len()) {
            let item = &self.models[index];
            ui.add(egui::Label::new(egui::RichText::new(&item.name).strong()).truncate())
                .on_hover_text(&item.name);
            let [min, max] = item.bounds;
            egui::Grid::new("property_grid")
                .num_columns(2)
                .striped(true)
                .show(ui, |ui| {
                    ui.label("拓扑类型"); ui.label("Solid"); ui.end_row();
                    ui.label("体积"); ui.label(format!("{:.3}", item.volume)); ui.end_row();
                    ui.label("表面积"); ui.label(format!("{:.3}", item.area)); ui.end_row();
                    ui.label("包围盒 X"); ui.label(format!("{:.3} ～ {:.3}", min.x, max.x)); ui.end_row();
                    ui.label("包围盒 Y"); ui.label(format!("{:.3} ～ {:.3}", min.y, max.y)); ui.end_row();
                    ui.label("包围盒 Z"); ui.label(format!("{:.3} ～ {:.3}", min.z, max.z)); ui.end_row();
                });
            if let Some(edge_id) = self.selected_edge {
                ui.separator();
                ui.strong("拓扑边选择");
                ui.label(format!("Edge segment: #{edge_id}"));
                ui.label("已高亮所选网格边段");
            }
            if let Some(face_id) = self.selected_face {
                ui.separator();
                ui.strong("拓扑面选择");
                ui.label(format!("Face ID: {face_id}"));
                if let Some(face) = self.face_details_by_model.get(index).and_then(|faces| faces.get(&face_id)) {
                    ui.label(format!("面积: {:.3}", face.area));
                    ui.label(format!("中心: {:.3}, {:.3}, {:.3}", face.center.x, face.center.y, face.center.z));
                }
            }
        } else {
            ui.label("请选择模型树中的实体");
        }
    }
}

impl eframe::App for MyCadApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.poll_step_load(ui.ctx());
        egui::Panel::top("menu").resizable(false).show(ui, |ui| {
            egui::MenuBar::new().ui(ui, |ui| {
                ui.menu_button("文件", |ui| {
                    if ui.button("打开模型…").clicked() {
                        ui.close();
                        self.open_step();
                    }
                    if ui.button("保存").clicked() {
                        ui.close();
                        self.save_step();
                    }
                    if ui.button("另存为…").clicked() {
                        ui.close();
                        self.save_step_as();
                    }
                    ui.separator();
                    if ui.button("退出").clicked() {
                        ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
                    }
                });
                ui.menu_button("视图", |ui| {
                    if ui.button("适合窗口").clicked() {
                        self.fit_all();
                        ui.close();
                    }
                    if ui.checkbox(&mut self.show_grid, "显示网格").changed() {
                        self.grid_dirty = true;
                        self.geometry_dirty = true;
                        self.render_dirty = true;
                    }
                    ui.separator();
                    if ui.selectable_label(self.camera.orthographic, "正交投影").clicked() {
                        self.camera.orthographic = true;
                        self.render_dirty = true;
                    }
                    if ui.selectable_label(!self.camera.orthographic, "透视投影").clicked() {
                        self.camera.orthographic = false;
                        self.render_dirty = true;
                    }
                });
                ui.menu_button("帮助", |ui| {
                    ui.label("MYcad Rust Edition");
                    ui.label("egui 0.38 · wgpu 30 · cadrum 0.9");
                });
            });
        });

        egui::Panel::top("toolbar").resizable(false).show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                if ui.button("📂 打开模型").clicked() {
                    self.open_step();
                }
                if ui.button("焊缝识别").clicked() {
                    self.detect_weld_candidates();
                }
                if ui.button("💾 保存").clicked() {
                    self.save_step();
                }
                ui.separator();
                if ui.button("⌖ 适合窗口").clicked() {
                    self.fit_all();
                }
                ui.separator();
                ui.label(egui::RichText::new("MYcad").strong().color(Color32::from_rgb(120, 180, 235)));
                ui.label("Rust · egui 0.38 · wgpu 30 · cadrum 0.9");
            });
        });

        egui::Panel::bottom("status").exact_size(24.0).show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label("MYcad");
                ui.separator();
                ui.label(&self.status);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(format!("{} / {} 个实体可见", self.visible_model_count, self.models.len()));
                    ui.separator();
                    ui.label("单位：mm");
                });
            });
        });

        egui::Panel::bottom("console")
            .default_size(130.0)
            .resizable(true)
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.strong("输出");
                    ui.separator();
                    if ui.button("清空").clicked() {
                        self.log.clear();
                    }
                });
                egui::ScrollArea::vertical()
                    .stick_to_bottom(true)
                    .show(ui, |ui| {
                        for line in &self.log {
                            ui.label(
                                egui::RichText::new(line)
                                    .monospace()
                                    .size(12.0)
                                    .color(Color32::from_rgb(190, 198, 210)),
                            );
                        }
                    });
            });

        egui::Panel::left("model_tree")
            .default_size(230.0)
            .min_size(165.0)
            .max_size(340.0)
            .resizable(true)
            .show(ui, |ui| {
                // The panel, scroll viewport, and each tree row all have a hard
                // width ceiling; imported names must never participate in sizing.
                let panel_width = ui.available_width().clamp(165.0, 340.0);
                ui.set_width(panel_width);
                ui.set_max_width(340.0);
                ui.set_min_width(0.0);
                ui.heading("模型结构");
                ui.horizontal(|ui| {
                    if ui.small_button("全部显示").clicked() {
                        for model in &mut self.models {
                            model.visible = true;
                        }
                        self.visible_model_count = self.models.len();
                        self.visible_triangles = self.total_triangles;
                        self.mark_all_models_dirty();
                        self.grid_dirty = true;
                        self.geometry_dirty = true;
                        self.render_dirty = true;
                    }
                    if ui.small_button("全部隐藏").clicked() {
                        for model in &mut self.models {
                            model.visible = false;
                        }
                        self.visible_model_count = 0;
                        self.visible_triangles = 0;
                        self.selected_model = None;
                        self.selected_face = None;
                        self.selected_edge = None;
                        self.mark_all_models_dirty();
                        self.grid_dirty = true;
                        self.geometry_dirty = true;
                        self.render_dirty = true;
                    }
                });
                ui.separator();
                let mut tree_actions = Vec::new();
                {
                    if self.model_tree_cache.is_none() {
                        self.model_tree_cache = Some(build_model_tree(&self.models));
                    }
                    let tree = self.model_tree_cache.as_ref().expect("model tree cache initialized");
                    egui::ScrollArea::vertical()
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            ui.set_width(panel_width);
                            ui.set_max_width(340.0);
                            ui.set_min_width(0.0);
                            draw_model_tree_node(ui, tree, &self.models, &mut tree_actions);
                        });
                }
                for action in tree_actions {
                    match action {
                        ModelTreeAction::SetVisibility(indices, visible) => {
                            for index in indices {
                                if index >= self.models.len() || self.models[index].visible == visible {
                                    continue;
                                }
                                self.models[index].visible = visible;
                                let triangle_count = self.meshes.get(index).map_or(0, |mesh| mesh.indices.len() / 3);
                                if visible {
                                    self.visible_model_count += 1;
                                    self.visible_triangles += triangle_count;
                                } else {
                                    self.visible_model_count = self.visible_model_count.saturating_sub(1);
                                    self.visible_triangles = self.visible_triangles.saturating_sub(triangle_count);
                                }
                                self.mark_model_dirty(index);
                                if !visible && self.selected_model == Some(index) {
                                    self.selected_model = None;
                                    self.selected_face = None;
                                    self.selected_edge = None;
                                }
                            }
                            self.grid_dirty = true;
                            self.geometry_dirty = true;
                            self.render_dirty = true;
                        }
                        ModelTreeAction::Select(index) if self.models.get(index).is_some_and(|model| model.visible) => {
                            if let Some(previous) = self.selected_model {
                                self.mark_model_dirty(previous);
                            }
                            self.selected_model = Some(index);
                            self.mark_model_dirty(index);
                            self.selected_face = None;
                            self.selected_edge = None;
                            self.geometry_dirty = true;
                            self.render_dirty = true;
                        }
                        ModelTreeAction::Select(_) => {}
                    }
                }
                ui.with_layout(egui::Layout::bottom_up(egui::Align::Min), |ui| {
                    ui.separator();
                    ui.label(format!("可见实体：{} / {}", self.visible_model_count, self.models.len()));
                });
            });

        egui::Panel::right("properties")
            .default_size(270.0)
            .min_size(220.0)
            .resizable(true)
            .show(ui, |ui| {
                self.draw_properties(ui);
                self.draw_weld_candidates(ui);
            });

        egui::CentralPanel::default().show(ui, |ui| self.draw_viewport(ui));
    }
}

fn nice_grid_step(raw: f64) -> f64 {
    let power = 10.0_f64.powf(raw.max(0.001).log10().floor());
    let normalized = raw / power;
    let factor = if normalized < 2.0 {
        1.0
    } else if normalized < 5.0 {
        2.0
    } else {
        5.0
    };
    factor * power
}

fn ray_intersects_aabb(origin: DVec3, direction: DVec3, min: DVec3, max: DVec3) -> bool {
    let mut t_near: f64 = 0.0;
    let mut t_far: f64 = f64::INFINITY;
    for (o, d, lo, hi) in [
        (origin.x, direction.x, min.x, max.x),
        (origin.y, direction.y, min.y, max.y),
        (origin.z, direction.z, min.z, max.z),
    ] {
        if d.abs() < 1.0e-12 {
            if o < lo || o > hi {
                return false;
            }
            continue;
        }
        let inverse = 1.0 / d;
        let mut t1 = (lo - o) * inverse;
        let mut t2 = (hi - o) * inverse;
        if t1 > t2 {
            std::mem::swap(&mut t1, &mut t2);
        }
        t_near = t_near.max(t1);
        t_far = t_far.min(t2);
        if t_far < t_near {
            return false;
        }
    }
    t_far >= 0.0
}

fn ray_triangle(origin: DVec3, direction: DVec3, a: DVec3, b: DVec3, c: DVec3) -> Option<f64> {
    let edge1 = b - a;
    let edge2 = c - a;
    let p = direction.cross(edge2);
    let determinant = edge1.dot(p);
    if determinant.abs() < 1.0e-10 {
        return None;
    }
    let inverse = 1.0 / determinant;
    let t = origin - a;
    let u = t.dot(p) * inverse;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = t.cross(edge1);
    let v = direction.dot(q) * inverse;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let distance = edge2.dot(q) * inverse;
    (distance > 0.0).then_some(distance)
}


#[cfg(test)]
mod model_tree_tests {
    use super::*;

    fn model(hierarchy: &[&str], name: &str) -> ModelItem {
        ModelItem {
            hierarchy: hierarchy.iter().map(|part| (*part).to_string()).collect(),
            hierarchy_keys: hierarchy.iter().map(|part| (*part).to_string()).collect(),
            name: name.to_string(),
            solid: None,
            visible: true,
            bounds: [DVec3::ZERO; 2],
            volume: 0.0,
            area: 0.0,
        }
    }

    fn model_with_keys(hierarchy: &[&str], keys: &[&str], name: &str) -> ModelItem {
        let mut item = model(hierarchy, name);
        item.hierarchy_keys = keys.iter().map(|key| (*key).to_string()).collect();
        item
    }

    #[test]
    fn same_parent_duplicate_names_keep_distinct_source_nodes() {
        let models = vec![
            model_with_keys(&["plant.rvm", "Equipment"], &["file:0", "node:17"], "Geometry 1"),
            model_with_keys(&["plant.rvm", "Equipment"], &["file:0", "node:42"], "Geometry 2"),
        ];
        let tree = build_model_tree(&models);
        let document = &tree.children[0];
        assert_eq!(document.children.len(), 2);
        assert_eq!(document.children[0].name, "Equipment");
        assert_eq!(document.children[1].name, "Equipment");
        assert_eq!(document.children[0].model_indices, vec![0]);
        assert_eq!(document.children[1].model_indices, vec![1]);
        assert_ne!(
            document.children[0].identity_path,
            document.children[1].identity_path
        );
    }

    #[test]
    fn group_nodes_collect_all_descendant_models_for_visibility() {
        let models = vec![
            model(&["plant.rvm", "Unit A", "Pump"], "Geometry 1"),
            model(&["plant.rvm", "Unit A", "Pump"], "Geometry 2"),
            model(&["plant.rvm", "Unit A", "Valve"], "Geometry 3"),
            model(&["plant.rvm", "Unit B"], "Geometry 4"),
        ];
        let tree = build_model_tree(&models);
        let plant = &tree.children[0];
        let unit_a = &plant.children[0];
        assert_eq!(unit_a.model_indices, vec![0, 1, 2]);
        assert_eq!(unit_a.children[0].model_indices, vec![0, 1]);
        assert_eq!(unit_a.children[1].model_indices, vec![2]);
        assert_eq!(plant.children[1].model_indices, vec![3]);
    }

    #[test]
    fn identical_group_names_under_different_parents_remain_separate() {
        let models = vec![
            model(&["plant.rvm", "Unit A", "Pumps"], "Geometry 1"),
            model(&["plant.rvm", "Unit B", "Pumps"], "Geometry 2"),
        ];
        let tree = build_model_tree(&models);
        let plant = &tree.children[0];
        assert_eq!(plant.children.len(), 2);
        assert_eq!(plant.children[0].children[0].model_indices, vec![0]);
        assert_eq!(plant.children[1].children[0].model_indices, vec![1]);
    }
}
