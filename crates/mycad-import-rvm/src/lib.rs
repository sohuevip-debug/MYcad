use std::path::PathBuf;
use mycad_import_types::ImportedModel;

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
            .args(rvm_attribute_sidecars(path))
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

fn rvm_attribute_sidecars(path: &std::path::Path) -> Vec<PathBuf> {
    ["att", "txt"].into_iter()
        .map(|extension| path.with_extension(extension))
        .filter(|candidate| candidate.is_file())
        .collect()
}
