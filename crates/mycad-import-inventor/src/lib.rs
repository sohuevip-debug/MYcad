//! Standalone Autodesk Inventor container reader for MYcad.
//!
//! This crate deliberately does not depend on cadmpeg. The first migration
//! stage owns Compound File Binary (CFB/OLE) access and exposes bounded stream
//! reads. IPT/IAM record decoding and geometry extraction are implemented in
//! subsequent stages before the application switches away from the legacy
//! importer.

use std::{
    collections::BTreeMap,
    io::Read,
    path::{Path, PathBuf},
};


/// Semantic role of a stream in an Inventor compound document.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum StreamRole {
    RseStorage,
    SegmentRegistry,
    DatabaseRevisionInfo,
    Database,
    SegmentMetadata,
    SegmentBulk,
    Protein,
    ExternalReference,
    Other,
}

/// A paired metadata/bulk segment. Missing sides are retained for diagnostics.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SegmentPair {
    pub token: String,
    pub metadata_stream: Option<String>,
    pub bulk_stream: Option<String>,
}

/// Structural inventory derived from the CFB directory tree.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct ContainerInventory {
    pub has_rse_storage: bool,
    pub has_segment_registry: bool,
    pub has_database_revision_info: bool,
    pub has_protein: bool,
    pub segments: Vec<SegmentPair>,
    pub other_streams: Vec<String>,
}

/// A stream stored inside an Inventor compound document.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct StreamInfo {
    /// Absolute path within the compound document.
    pub path: String,
}

/// An opened Inventor CFB document.
pub struct InventorDocument {
    compound: cfb::CompoundFile<std::fs::File>,
    streams: Vec<StreamInfo>,
}

impl InventorDocument {
    /// Open and index an IPT/IAM compound document.
    pub fn open(path: impl AsRef<Path>) -> Result<Self, String> {
        let path = path.as_ref();
        let mut compound = cfb::open(path)
            .map_err(|error| format!("Inventor CFB 容器打开失败：{}：{error}", path.display()))?;

        let streams = compound
            .walk()
            .filter(|entry| entry.is_stream())
            .map(|entry| StreamInfo {
                path: entry.path().to_string_lossy().into_owned(),
            })
            .collect();

        Ok(Self { compound, streams })
    }

    /// Build an Inventor-specific inventory of the RSe stream structure.
    pub fn inventory(&self) -> ContainerInventory {
        let mut result = ContainerInventory::default();
        let mut segments = BTreeMap::<String, (Option<String>, Option<String>)>::new();

        for stream in &self.streams {
            let normalized = stream.path.trim_start_matches(['\\', '/']).replace('\\\\', "/");
            let lower = normalized.to_ascii_lowercase();
            if lower.starts_with("rsestorage/") {
                result.has_rse_storage = true;
            }
            if lower == "rsestorage" {
                result.has_rse_storage = true;
            } else if lower == "rsestorage/rseseginfo" {
                result.has_segment_registry = true;
            } else if lower == "rsestorage/rsedbrevisioninfo" {
                result.has_database_revision_info = true;
            } else if lower == "protein" {
                result.has_protein = true;
            } else if lower.starts_with("rsestorage/refdfiles/") || lower == "ufrxdoc" {
                result.other_streams.push(stream.path.clone());
            } else if let Some(name) = direct_rse_child(&normalized) {
                let (prefix, token) = name.split_at(1);
                if !token.is_empty() && !token.contains('#') && !token.chars().any(char::is_whitespace) {
                    let pair = segments.entry(token.to_string()).or_default();
                    if prefix.eq_ignore_ascii_case("m") {
                        pair.0 = Some(stream.path.clone());
                    } else if prefix.eq_ignore_ascii_case("b") {
                        pair.1 = Some(stream.path.clone());
                    } else {
                        result.other_streams.push(stream.path.clone());
                    }
                } else {
                    result.other_streams.push(stream.path.clone());
                }
            } else {
                result.other_streams.push(stream.path.clone());
            }
        }

        result.segments = segments.into_iter().map(|(token, (metadata_stream, bulk_stream))| {
            SegmentPair { token, metadata_stream, bulk_stream }
        }).collect();
        result
    }

    /// Enumerate all streams in the document, in storage-tree traversal order.
    pub fn streams(&self) -> &[StreamInfo] {
        &self.streams
    }

    /// Read one stream with an explicit upper bound to avoid unbounded
    /// allocations when inspecting malformed or hostile CAD documents.
    pub fn read_stream(
        &mut self,
        stream_path: impl AsRef<Path>,
        max_bytes: usize,
    ) -> Result<Vec<u8>, String> {
        let stream_path = stream_path.as_ref();
        let key = stream_path.to_string_lossy();
        if !self.streams.iter().any(|stream| stream.path == key.as_ref()) {
            return Err(format!("Inventor 文档中不存在数据流：{key}"));
        }

        let mut stream = self.compound.open_stream(stream_path)
            .map_err(|error| format!("打开 Inventor 数据流 {key} 失败：{error}"))?;
        let declared_len = stream.len();
        if declared_len > max_bytes as u64 {
            return Err(format!(
                "Inventor 数据流 {key} 超出读取上限：{declared_len} > {max_bytes}"
            ));
        }

        let mut bytes = Vec::with_capacity(declared_len as usize);
        stream.take(max_bytes as u64 + 1).read_to_end(&mut bytes)
            .map_err(|error| format!("读取 Inventor 数据流 {key} 失败：{error}"))?;
        if bytes.len() > max_bytes {
            return Err(format!("Inventor 数据流 {key} 实际读取长度超过上限 {max_bytes}"));
        }
        Ok(bytes)
    }

    /// Return all stream paths matching a case-insensitive path fragment.
    pub fn find_streams(&self, fragment: &str) -> Vec<&StreamInfo> {
        let needle = fragment.to_ascii_lowercase();
        self.streams
            .iter()
            .filter(|stream| stream.path.to_ascii_lowercase().contains(&needle))
            .collect()
    }

    /// Return the document's indexed stream paths.
    pub fn stream_paths(&self) -> Vec<PathBuf> {
        self.streams.iter().map(|stream| PathBuf::from(&stream.path)).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_missing_document() {
        let result = InventorDocument::open("this-file-does-not-exist.ipt");
        assert!(result.is_err());
    }
}

fn direct_rse_child(path: &str) -> Option<&str> {
    let (storage, child) = path.split_once('/')?;
    if !storage.eq_ignore_ascii_case("RSeStorage") || child.is_empty() || child.contains('/') {
        return None;
    }
    Some(child)
}
