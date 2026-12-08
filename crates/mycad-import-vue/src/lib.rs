/// Parse VUE and its supported ATT sidecar through vue-rs's native Parser-to-IR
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

    import_with_diagnostics(path).map(|(models, _)| models)
}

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
