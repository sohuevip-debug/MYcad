use cadrum::{DVec3, Mesh, Scene2D, SceneOption, Solid};
use eframe::egui::{self, Color32, Pos2, Rect, Sense, Stroke, Vec2};
use std::fs::File;
use std::path::PathBuf;

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("MYcad")
            .with_inner_size([1440.0, 900.0])
            .with_min_inner_size([1000.0, 650.0]),
        ..Default::default()
    };
    eframe::run_native(
        "MYcad",
        options,
        Box::new(|cc| Ok(Box::new(MyCadApp::new(cc)))),
    )
}

struct ModelItem {
    name: String,
    solid: Solid,
}

struct MyCadApp {
    models: Vec<ModelItem>,
    mesh: Option<Mesh>,
    scene: Option<Scene2D>,
    selected: Option<usize>,
    current_file: Option<PathBuf>,
    log: Vec<String>,
    zoom: f32,
    pan: Vec2,
    show_grid: bool,
    status: String,
}

impl MyCadApp {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let mut style = (*cc.egui_ctx.style()).clone();
        style.visuals = egui::Visuals::dark();
        style.visuals.panel_fill = Color32::from_rgb(37, 42, 50);
        style.visuals.window_fill = Color32::from_rgb(42, 47, 56);
        style.spacing.item_spacing = Vec2::new(8.0, 7.0);
        cc.egui_ctx.set_style(style);

        let mut app = Self {
            models: Vec::new(),
            mesh: None,
            scene: None,
            selected: None,
            current_file: None,
            log: vec!["MYcad Rust edition 已启动。".into()],
            zoom: 1.0,
            pan: Vec2::ZERO,
            show_grid: true,
            status: "就绪".into(),
        };
        app.add_demo_model();
        app
    }

    fn log(&mut self, message: impl Into<String>) {
        self.log.push(message.into());
        if self.log.len() > 500 {
            self.log.remove(0);
        }
    }

    fn add_demo_model(&mut self) {
        let block = Solid::cube(DVec3::ZERO, DVec3::new(80.0, 55.0, 35.0))
            .translate(DVec3::new(-40.0, -27.5, -17.5))
            .color("#8aa9c9");
        self.models.push(ModelItem {
            name: "示例零件（长方体）".into(),
            solid: block,
        });
        self.selected = Some(0);
        self.rebuild_mesh();
        self.log("已创建示例模型。打开 STEP 文件可替换当前文档。");
    }

    fn rebuild_mesh(&mut self) {
        if self.models.is_empty() {
            self.mesh = None;
            self.scene = None;
            return;
        }
        let solids: Vec<Solid> = self.models.iter().map(|item| item.solid.clone()).collect();
        match Solid::mesh(solids.iter(), Default::default()) {
            Ok(mesh) => {
                self.scene = Some(mesh.scene(SceneOption {
                    view: DVec3::new(1.0, 1.0, 1.2),
                    up: DVec3::Z,
                    shading: true,
                    ..Default::default()
                }));
                self.mesh = Some(mesh);
                self.zoom = 1.0;
                self.pan = Vec2::ZERO;
                self.status = format!("模型已更新：{} 个实体", self.models.len());
            }
            Err(error) => {
                self.mesh = None;
                self.scene = None;
                self.status = format!("网格生成失败：{error:?}");
                self.log(self.status.clone());
            }
        }
    }

    fn open_step(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("STEP 模型", &["step", "stp"])
            .pick_file()
        else {
            return;
        };
        self.status = format!("正在读取 {}", path.display());
        match File::open(&path).map_err(|e| format!("文件打开失败：{e}"))
            .and_then(|mut file| Solid::read_step(&mut file).map_err(|e| format!("STEP 解析失败：{e:?}")))
        {
            Ok(solids) if !solids.is_empty() => {
                self.models = solids.into_iter().enumerate().map(|(i, solid)| ModelItem {
                    name: format!("实体 {:03}", i + 1),
                    solid,
                }).collect();
                self.selected = Some(0);
                self.current_file = Some(path.clone());
                self.rebuild_mesh();
                self.log(format!("STEP 导入成功：{} 个实体，{}", self.models.len(), path.display()));
                self.status = format!("已打开：{}", path.display());
            }
            Ok(_) => {
                self.status = "STEP 文件中没有可用实体".into();
                self.log(self.status.clone());
            }
            Err(error) => {
                self.status = error.clone();
                self.log(error);
            }
        }
    }

    fn save_step_as(&mut self) {
        if self.models.is_empty() {
            self.status = "没有可保存的模型".into();
            return;
        }
        let path = rfd::FileDialog::new()
            .add_filter("STEP 模型", &["step", "stp"])
            .set_file_name("model.step")
            .save_file();
        let Some(path) = path else { return };
        self.write_step(path);
    }

    fn save_step(&mut self) {
        if let Some(path) = self.current_file.clone() {
            self.write_step(path);
        } else {
            self.save_step_as();
        }
    }

    fn write_step(&mut self, path: PathBuf) {
        let result = File::create(&path)
            .map_err(|e| format!("无法创建文件：{e}"))
            .and_then(|mut file| {
                let solids: Vec<Solid> = self.models.iter().map(|item| item.solid.clone()).collect();
                Solid::write_step(solids.iter(), &mut file).map_err(|e| format!("STEP 写入失败：{e:?}"))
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

    fn fit_view(&mut self) {
        self.zoom = 1.0;
        self.pan = Vec2::ZERO;
    }

    fn draw_viewport(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("三维视口").strong());
            ui.separator();
            if ui.button("适合窗口").clicked() { self.fit_view(); }
            ui.checkbox(&mut self.show_grid, "网格");
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(format!("缩放 {:.0}%", self.zoom * 100.0));
            });
        });
        ui.separator();

        let available = ui.available_size();
        let (rect, response) = ui.allocate_exact_size(available, Sense::drag());
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 3.0, Color32::from_rgb(25, 29, 35));

        if self.show_grid {
            let step = 25.0 * self.zoom.clamp(0.25, 4.0);
            let center = rect.center() + self.pan;
            let grid = Color32::from_rgb(42, 48, 57);
            let mut x = center.x.rem_euclid(step);
            while x < rect.width() {
                painter.line_segment([Pos2::new(rect.left() + x, rect.top()), Pos2::new(rect.left() + x, rect.bottom())], Stroke::new(1.0, grid));
                x += step;
            }
            let mut y = center.y.rem_euclid(step);
            while y < rect.height() {
                painter.line_segment([Pos2::new(rect.left(), rect.top() + y), Pos2::new(rect.right(), rect.top() + y)], Stroke::new(1.0, grid));
                y += step;
            }
            painter.line_segment([Pos2::new(rect.left(), center.y), Pos2::new(rect.right(), center.y)], Stroke::new(1.0, Color32::from_rgb(105, 65, 65)));
            painter.line_segment([Pos2::new(center.x, rect.top()), Pos2::new(center.x, rect.bottom())], Stroke::new(1.0, Color32::from_rgb(65, 95, 125)));
        }

        if let Some(scene) = &self.scene {
            let bounds = scene_bounds(scene);
            if let Some((min, max)) = bounds {
                let span = (max - min).max(Vec2::splat(1.0));
                let scale = (rect.width() / span.x).min(rect.height() / span.y) * 0.72 * self.zoom;
                let origin = rect.center() + self.pan;
                let map = |p: egui::Vec2| -> Pos2 {
                    Pos2::new(origin.x + (p.x - (min.x + max.x) * 0.5) * scale,
                              origin.y - (p.y - (min.y + max.y) * 0.5) * scale)
                };

                for (triangle, color) in scene.triangles.iter().zip(scene.color.iter()) {
                    let points = vec![
                        map(Vec2::new(triangle[0].x as f32, triangle[0].y as f32)),
                        map(Vec2::new(triangle[1].x as f32, triangle[1].y as f32)),
                        map(Vec2::new(triangle[2].x as f32, triangle[2].y as f32)),
                    ];
                    painter.add(egui::Shape::convex_polygon(
                        points,
                        Color32::from_rgb(color[0], color[1], color[2]),
                        Stroke::new(0.35, Color32::from_rgb(20, 23, 28)),
                    ));
                }
                draw_polylines(&painter, &scene.edges_visible, &map, Color32::from_rgb(12, 15, 19), 1.1);
                draw_polylines(&painter, &scene.edges_hidden, &map, Color32::from_gray(105), 0.7);
            }
        } else {
            painter.text(rect.center(), egui::Align2::CENTER_CENTER,
                "打开 STEP 文件以显示模型", egui::FontId::proportional(18.0),
                Color32::from_gray(150));
        }

        if response.hovered() {
            let scroll = ui.input(|i| i.raw_scroll_delta.y);
            if scroll != 0.0 {
                self.zoom = (self.zoom * (1.0 + scroll * 0.001)).clamp(0.1, 12.0);
            }
        }
        if response.dragged() {
            self.pan += response.drag_delta();
        }
    }
}

impl eframe::App for MyCadApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        egui::TopBottomPanel::top("main_menu").show(ctx, |ui| {
            egui::MenuBar::new().ui(ui, |ui| {
                ui.menu_button("文件", |ui| {
                    if ui.button("打开 STEP…").clicked() { ui.close(); self.open_step(); }
                    if ui.button("保存").clicked() { ui.close(); self.save_step(); }
                    if ui.button("另存为…").clicked() { ui.close(); self.save_step_as(); }
                    ui.separator();
                    if ui.button("退出").clicked() { ctx.send_viewport_cmd(egui::ViewportCommand::Close); }
                });
                ui.menu_button("视图", |ui| {
                    if ui.button("适合窗口").clicked() { self.fit_view(); ui.close(); }
                    ui.checkbox(&mut self.show_grid, "显示网格");
                });
                ui.menu_button("帮助", |ui| {
                    ui.label("MYcad Rust Edition");
                    ui.label("egui + cadrum / OpenCASCADE");
                });
            });
        });

        egui::TopBottomPanel::top("toolbar").show(ctx, |ui| {
            ui.horizontal(|ui| {
                if ui.button("📂 打开").clicked() { self.open_step(); }
                if ui.button("💾 保存").clicked() { self.save_step(); }
                ui.separator();
                if ui.button("⌖ 适合窗口").clicked() { self.fit_view(); }
                ui.separator();
                ui.label(egui::RichText::new("MYcad").strong().color(Color32::from_rgb(120, 180, 235)));
                ui.label("Rust · egui 0.38 · cadrum 0.9");
            });
        });

        egui::SidePanel::left("model_tree")
            .default_width(235.0).min_width(180.0).resizable(true)
            .show(ctx, |ui| {
                ui.heading("模型结构");
                ui.separator();
                egui::ScrollArea::vertical().show(ui, |ui| {
                    ui.collapsing("📦 文档", |ui| {
                        for (index, item) in self.models.iter().enumerate() {
                            let selected = self.selected == Some(index);
                            if ui.selectable_label(selected, format!("◇ {}", item.name)).clicked() {
                                self.selected = Some(index);
                            }
                        }
                    });
                });
                ui.with_layout(egui::Layout::bottom_up(egui::Align::LEFT), |ui| {
                    ui.separator();
                    ui.label(format!("实体数量：{}", self.models.len()));
                });
            });

        egui::SidePanel::right("properties")
            .default_width(265.0).min_width(210.0).resizable(true)
            .show(ctx, |ui| {
                ui.heading("属性");
                ui.separator();
                if let Some(index) = self.selected.filter(|i| *i < self.models.len()) {
                    let item = &self.models[index];
                    ui.label(egui::RichText::new(&item.name).strong());
                    ui.separator();
                    let [min, max] = item.solid.bounding_box();
                    egui::Grid::new("property_grid").num_columns(2).striped(true).show(ui, |ui| {
                        ui.label("实体序号"); ui.label((index + 1).to_string()); ui.end_row();
                        ui.label("拓扑类型"); ui.label("Solid"); ui.end_row();
                        ui.label("体积"); ui.label(format!("{:.3}", item.solid.volume())); ui.end_row();
                        ui.label("表面积"); ui.label(format!("{:.3}", item.solid.area())); ui.end_row();
                        ui.label("包围盒 X"); ui.label(format!("{:.3} ～ {:.3}", min.x, max.x)); ui.end_row();
                        ui.label("包围盒 Y"); ui.label(format!("{:.3} ～ {:.3}", min.y, max.y)); ui.end_row();
                        ui.label("包围盒 Z"); ui.label(format!("{:.3} ～ {:.3}", min.z, max.z)); ui.end_row();
                    });
                } else {
                    ui.label("请选择模型树中的实体");
                }
            });

        egui::TopBottomPanel::bottom("console").resizable(true).default_height(145.0).show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.strong("输出");
                ui.separator();
                ui.label(&self.status);
                if ui.button("清空").clicked() { self.log.clear(); }
            });
            ui.separator();
            egui::ScrollArea::vertical().stick_to_bottom(true).show(ui, |ui| {
                for line in &self.log {
                    ui.label(egui::RichText::new(line).monospace().size(12.0).color(Color32::from_rgb(190, 198, 210)));
                }
            });
        });

        egui::CentralPanel::default().show(ctx, |ui| self.draw_viewport(ui));

        egui::TopBottomPanel::bottom("status_bar").exact_height(24.0).show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.label("MYcad");
                ui.separator();
                ui.label(&self.status);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(format!("{} 个实体", self.models.len()));
                    ui.separator();
                    ui.label("单位：mm");
                });
            });
        });
    }
}

fn scene_bounds(scene: &Scene2D) -> Option<(Vec2, Vec2)> {
    let mut min = Vec2::splat(f32::INFINITY);
    let mut max = Vec2::splat(f32::NEG_INFINITY);
    for triangle in &scene.triangles {
        for point in triangle {
            min.x = min.x.min(point.x as f32);
            min.y = min.y.min(point.y as f32);
            max.x = max.x.max(point.x as f32);
            max.y = max.y.max(point.y as f32);
        }
    }
    if min.x.is_finite() && max.x.is_finite() { Some((min, max)) } else { None }
}

fn draw_polylines(
    painter: &egui::Painter,
    points: &[cadrum::DVec2],
    map: &impl Fn(Vec2) -> Pos2,
    color: Color32,
    width: f32,
) {
    let mut previous: Option<Pos2> = None;
    for point in points {
        if point.x.is_nan() || point.y.is_nan() {
            previous = None;
            continue;
        }
        let current = map(Vec2::new(point.x as f32, point.y as f32));
        if let Some(last) = previous {
            painter.line_segment([last, current], Stroke::new(width, color));
        }
        previous = Some(current);
    }
}
