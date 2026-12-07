//! Standalone Autodesk Inventor container reader for MYcad.
//!
//! This crate deliberately does not depend on cadmpeg. The first migration
//! stage owns Compound File Binary (CFB/OLE) access and exposes bounded stream
//! reads. IPT/IAM record decoding and geometry extraction are implemented in
//! subsequent stages before the application switches away from the legacy
//! importer.

use std::{
    collections::{BTreeMap, BTreeSet},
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
    pub databases: Vec<DatabaseStream>,
    pub external_references: Vec<String>,
    pub other_streams: Vec<String>,
}

/// A versioned RSe database stream stored below `RSeStorage/V<n>`.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DatabaseStream {
    pub band: u32,
    pub path: String,
}

/// The declaration at the start of an RSe segment metadata stream.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SegmentMetadataHeader {
    pub marker: String,
    pub version: u16,
}

/// The fixed 18-byte envelope at the start of an RSe bulk stream.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SegmentBulkHeader {
    pub prefix: [u8; 16],
    pub form: u16,
    pub compression_method: u8,
}

/// The schema and document-version declaration stored in an RSeDb stream.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DatabaseStreamHeader {
    pub id: [u8; 16],
    pub schema: u32,
    pub created_by: VersionTuple,
    pub created_filetime: u64,
    pub saved_by: VersionTuple,
    pub saved_filetime: u64,
    pub note: String,
}

/// Inventor's compact three-part version plus five state bytes.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct VersionTuple {
    pub revision: u8,
    pub minor: u8,
    pub major: u8,
    pub state: [u8; 5],
}

/// A compact entry from the RSe segment registry.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RegistrySegment {
    pub display_name: String,
    pub segment_id: [u8; 16],
    pub revision_id: [u8; 16],
    pub type_name: String,
    pub version: VersionTuple,
    pub object_count: usize,
    pub node_count: usize,
}

/// The segment identities and names stored in RSeSegInfo.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SegmentRegistryHeader {
    pub segments: Vec<RegistrySegment>,
    pub primary_ids: Vec<[u8; 16]>,
    pub secondary_ids: Vec<[u8; 16]>,
}

/// Revision table declarations stored in RSeDbRevisionInfo.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RevisionTableHeader {
    pub version: u32,
    pub revision_ids: Vec<[u8; 16]>,
}

/// Directory entry kind in the CFB storage tree.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DirectoryEntryKind {
    Storage,
    Stream,
}

/// A directory entry, including storage nodes which are not readable streams.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DirectoryEntryInfo {
    pub path: String,
    pub kind: DirectoryEntryKind,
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
    entries: Vec<DirectoryEntryInfo>,
    streams: Vec<StreamInfo>,
}

impl InventorDocument {
    /// Open and index an IPT/IAM compound document.
    pub fn open(path: impl AsRef<Path>) -> Result<Self, String> {
        let path = path.as_ref();
        let mut compound = cfb::open(path)
            .map_err(|error| format!("Inventor CFB 容器打开失败：{}：{error}", path.display()))?;

        let entries = compound
            .walk()
            .filter_map(|entry| {
                let path = entry.path().to_string_lossy().into_owned();
                if entry.is_root() || path.is_empty() {
                    return None;
                }
                let kind = if entry.is_storage() {
                    DirectoryEntryKind::Storage
                } else if entry.is_stream() {
                    DirectoryEntryKind::Stream
                } else {
                    return None;
                };
                Some(DirectoryEntryInfo { path, kind })
            })
            .collect::<Vec<_>>();
        let streams = entries
            .iter()
            .filter(|entry| entry.kind == DirectoryEntryKind::Stream)
            .map(|entry| StreamInfo { path: entry.path.clone() })
            .collect();

        Ok(Self { compound, entries, streams })
    }

    /// Build an Inventor-specific inventory of the RSe directory and stream structure.
    pub fn inventory(&self) -> ContainerInventory {
        let mut result = ContainerInventory::default();
        let mut segments = BTreeMap::<String, (Option<String>, Option<String>)>::new();
        let mut database_seen = BTreeSet::new();

        // CFB storages are directory nodes, not streams. Inspect them separately
        // so an empty or damaged RSeStorage is still reported accurately.
        for entry in &self.entries {
            if entry.kind != DirectoryEntryKind::Storage {
                continue;
            }
            let normalized = normalize_path(&entry.path);
            if normalized.eq_ignore_ascii_case("RSeStorage") {
                result.has_rse_storage = true;
            }
        }

        for stream in &self.streams {
            let normalized = normalize_path(&stream.path);
            match classify_path(&normalized, DirectoryEntryKind::Stream) {
                StreamRole::RseStorage => result.has_rse_storage = true,
                StreamRole::SegmentRegistry => result.has_segment_registry = true,
                StreamRole::DatabaseRevisionInfo => result.has_database_revision_info = true,
                StreamRole::Protein => result.has_protein = true,
                StreamRole::Database => {
                    if let Some(band) = database_band(&normalized) {
                        if database_seen.insert((band, normalized.to_ascii_lowercase())) {
                            result.databases.push(DatabaseStream {
                                band,
                                path: stream.path.clone(),
                            });
                        }
                    }
                }
                StreamRole::ExternalReference => result.external_references.push(stream.path.clone()),
                StreamRole::SegmentMetadata | StreamRole::SegmentBulk => {
                    if let Some(name) = direct_rse_child(&normalized) {
                        if let Some((prefix, token)) = segment_child(name) {
                            let pair = segments.entry(token.to_string()).or_default();
                            if prefix == 'M' || prefix == 'm' {
                                pair.0 = Some(stream.path.clone());
                            } else {
                                pair.1 = Some(stream.path.clone());
                            }
                        } else {
                            result.other_streams.push(stream.path.clone());
                        }
                    } else {
                        result.other_streams.push(stream.path.clone());
                    }
                }
                StreamRole::Other => result.other_streams.push(stream.path.clone()),
            }
        }

        result.databases.sort_by_key(|database| database.band);
        result.segments = segments.into_iter().map(|(token, (metadata_stream, bulk_stream))| {
            SegmentPair { token, metadata_stream, bulk_stream }
        }).collect();
        result
    }

    /// Enumerate all directory entries, including storage nodes.
    pub fn directory_entries(&self) -> &[DirectoryEntryInfo] {
        &self.entries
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

        let capacity = usize::try_from(declared_len)
            .map_err(|_| format!("Inventor 数据流 {key} 在当前平台上过大"))?;
        let limit = u64::try_from(max_bytes).unwrap_or(u64::MAX).saturating_add(1);
        // Do not reserve the full declared stream length up front. A corrupt
        // CFB directory can claim a huge stream even when the caller sets a
        // bounded read limit.
        let mut bytes = Vec::with_capacity(capacity.min(1024 * 1024));
        stream.take(limit).read_to_end(&mut bytes)
            .map_err(|error| format!("读取 Inventor 数据流 {key} 失败：{error}"))?;
        if bytes.len() > max_bytes {
            return Err(format!("Inventor 数据流 {key} 实际读取长度超过上限 {max_bytes}"));
        }
        Ok(bytes)
    }

    /// Read and decode the fixed declaration prefix of each paired M-stream.
    /// The remaining metadata body is intentionally left untouched for the
    /// next parser stage.
    pub fn inspect_segment_metadata_headers(
        &mut self,
        max_stream_bytes: usize,
    ) -> Vec<(String, Result<SegmentMetadataHeader, String>)> {
        let paths = self.inventory().segments.into_iter()
            .filter_map(|pair| pair.metadata_stream)
            .collect::<Vec<_>>();
        paths.into_iter().map(|path| {
            let parsed = self.read_stream(&path, max_stream_bytes)
                .and_then(|bytes| parse_segment_metadata_header(&bytes));
            (path, parsed)
        }).collect()
    }

    /// Decode the compact segment registry (names, type names and identities).
    pub fn inspect_segment_registry(
        &mut self,
        max_stream_bytes: usize,
    ) -> Result<Option<SegmentRegistryHeader>, String> {
        let Some(path) = self.find_exact_stream("RSeStorage/RSeSegInfo") else {
            return Ok(None);
        };
        let bytes = self.read_stream(&path, max_stream_bytes)?;
        parse_segment_registry_header(&bytes).map(Some)
    }

    /// Decode revision identifiers while retaining the declared table version.
    pub fn inspect_revision_table(
        &mut self,
        max_stream_bytes: usize,
    ) -> Result<Option<RevisionTableHeader>, String> {
        let Some(path) = self.find_exact_stream("RSeStorage/RSeDbRevisionInfo") else {
            return Ok(None);
        };
        let bytes = self.read_stream(&path, max_stream_bytes)?;
        parse_revision_table_header(&bytes).map(Some)
    }

    fn find_exact_stream(&self, expected: &str) -> Option<String> {
        self.streams.iter().find_map(|stream| {
            normalize_path(&stream.path).eq_ignore_ascii_case(expected)
                .then(|| stream.path.clone())
        })
    }

    /// Read the schema/version header of each RSeDb stream.
    pub fn inspect_database_headers(
        &mut self,
        max_stream_bytes: usize,
    ) -> Vec<(String, Result<DatabaseStreamHeader, String>)> {
        let paths = self.inventory().databases.into_iter()
            .map(|database| database.path)
            .collect::<Vec<_>>();
        paths.into_iter().map(|path| {
            let parsed = self.read_stream(&path, max_stream_bytes)
                .and_then(|bytes| parse_database_stream_header(&bytes));
            (path, parsed)
        }).collect()
    }

    /// Inspect the fixed envelope of each paired B-stream without expanding it.
    pub fn inspect_segment_bulk_headers(
        &mut self,
        max_stream_bytes: usize,
    ) -> Vec<(String, Result<SegmentBulkHeader, String>)> {
        let paths = self.inventory().segments.into_iter()
            .filter_map(|pair| pair.bulk_stream)
            .collect::<Vec<_>>();
        paths.into_iter().map(|path| {
            let parsed = self.read_stream(&path, max_stream_bytes)
                .and_then(|bytes| parse_segment_bulk_header(&bytes));
            (path, parsed)
        }).collect()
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
    fn classifies_rse_storage_database_and_segments() {
        assert_eq!(classify_path("RSeStorage", DirectoryEntryKind::Storage), StreamRole::RseStorage);
        assert_eq!(database_band("RSeStorage/V12/RSeDb"), Some(12));
        assert_eq!(database_band("RSeStorage/Vx/RSeDb"), None);
        assert_eq!(classify_path("RSeStorage/Mabc", DirectoryEntryKind::Stream), StreamRole::SegmentMetadata);
        assert_eq!(classify_path("RSeStorage/Babc", DirectoryEntryKind::Stream), StreamRole::SegmentBulk);
    }

    #[test]
    fn parses_rse_metadata_declaration_prefix() {
        let marker = b"RSe Meta Stream Version 8";
        let mut bytes = (marker.len() as u32).to_le_bytes().to_vec();
        bytes.extend_from_slice(marker);
        bytes.extend_from_slice(&8u16.to_le_bytes());
        assert_eq!(parse_segment_metadata_header(&bytes), Ok(SegmentMetadataHeader {
            marker: String::from_utf8(marker.to_vec()).unwrap(), version: 8,
        }));
    }

    #[test]
    fn parses_empty_rse_registry_and_revision_table() {
        let registry = [0u8; 12];
        assert_eq!(parse_segment_registry_header(&registry), Ok(SegmentRegistryHeader {
            segments: Vec::new(), primary_ids: Vec::new(), secondary_ids: Vec::new(),
        }));
        let revisions = [3u8, 0, 0, 0, 0, 0, 0, 0];
        assert_eq!(parse_revision_table_header(&revisions), Ok(RevisionTableHeader {
            version: 3, revision_ids: Vec::new(),
        }));
    }

    #[test]
    fn parses_rse_database_header() {
        let mut bytes = vec![0x11; 16];
        bytes.extend_from_slice(&31u32.to_le_bytes());
        bytes.extend_from_slice(&[1, 2, 3, 4, 5, 6, 7, 8]);
        bytes.extend_from_slice(&123u64.to_le_bytes());
        bytes.extend_from_slice(&[9, 10, 11, 12, 13, 14, 15, 16]);
        bytes.extend_from_slice(&456u64.to_le_bytes());
        bytes.extend_from_slice(&4u32.to_le_bytes());
        bytes.extend_from_slice(&[0x4D, 0x00, 0x4E, 0x00, 0x2D, 0x00, 0x56, 0x00]); // "MN-V"
        let parsed = parse_database_stream_header(&bytes).unwrap();
        assert_eq!(parsed.schema, 31);
        assert_eq!(parsed.created_by.major, 3);
        assert_eq!(parsed.saved_filetime, 456);
        assert_eq!(parsed.note, "MN-V");
    }

    #[test]
    fn rejects_rse_database_note_over_limit() {
        let mut bytes = vec![0u8; 16 + 4 + 8 + 8 + 8 + 8];
        bytes.extend_from_slice(&65_537u32.to_le_bytes());
        assert!(parse_database_stream_header(&bytes).is_err());
    }

    #[test]
    fn parses_rse_bulk_envelope_header() {
        let mut bytes = vec![0xA5; 16];
        bytes.extend_from_slice(&0x0101u16.to_le_bytes());
        assert_eq!(parse_segment_bulk_header(&bytes), Ok(SegmentBulkHeader {
            prefix: [0xA5; 16], form: 0x0101, compression_method: 1,
        }));
        assert!(parse_segment_bulk_header(&bytes[..17]).is_err());
    }

    #[test]
    fn rejects_missing_document() {
        let result = InventorDocument::open("this-file-does-not-exist.ipt");
        assert!(result.is_err());
    }
}

fn normalize_path(path: &str) -> String {
    path.trim_start_matches(['\\\\', '/']).replace('\\\\', "/")
}

fn classify_path(path: &str, kind: DirectoryEntryKind) -> StreamRole {
    if path.eq_ignore_ascii_case("RSeStorage") {
        return StreamRole::RseStorage;
    }
    if path.eq_ignore_ascii_case("RSeStorage/RSeSegInfo") {
        return StreamRole::SegmentRegistry;
    }
    if path.eq_ignore_ascii_case("RSeStorage/RSeDbRevisionInfo") {
        return StreamRole::DatabaseRevisionInfo;
    }
    if path.eq_ignore_ascii_case("Protein") {
        return StreamRole::Protein;
    }
    if path.eq_ignore_ascii_case("UFRxDoc") || path.to_ascii_lowercase().starts_with("rsestorage/refdfiles/") {
        return StreamRole::ExternalReference;
    }
    if database_band(path).is_some() {
        return StreamRole::Database;
    }
    if let Some(name) = direct_rse_child(path) {
        if let Some((prefix, _token)) = segment_child(name) {
            if prefix == 'M' || prefix == 'm' {
                return StreamRole::SegmentMetadata;
            }
            if prefix == 'B' || prefix == 'b' {
                return StreamRole::SegmentBulk;
            }
        }
    }
    let _ = kind;
    StreamRole::Other
}

fn segment_child(name: &str) -> Option<(char, &str)> {
    let prefix = name.chars().next()?;
    if !matches!(prefix, 'M' | 'm' | 'B' | 'b') {
        return None;
    }
    let token = name.get(prefix.len_utf8()..)?;
    if token.is_empty() || token.contains('#') || token.chars().any(char::is_whitespace) {
        return None;
    }
    Some((prefix, token))
}

fn database_band(path: &str) -> Option<u32> {
    let mut components = path.split('/');
    let storage = components.next()?;
    let band = components.next()?;
    let name = components.next()?;
    if !storage.eq_ignore_ascii_case("RSeStorage")
        || !name.eq_ignore_ascii_case("RSeDb")
        || components.next().is_some()
    {
        return None;
    }
    let digits = band.strip_prefix('V').or_else(|| band.strip_prefix('v'))?;
    if digits.is_empty() || !digits.bytes().all(|byte| byte.is_ascii_digit()) {
        return None;
    }
    digits.parse().ok()
}

fn parse_segment_registry_header(bytes: &[u8]) -> Result<SegmentRegistryHeader, String> {
    let mut cursor = ByteCursor::new(bytes);
    let count = cursor.count("segment count", 65_536)?;
    let mut segments = Vec::with_capacity(count);
    for _ in 0..count {
        let display_name = cursor.utf16("segment display name", 4_096)?;
        let segment_id = cursor.array::<16>("segment id")?;
        let revision_id = cursor.array::<16>("segment revision id")?;
        let _value = cursor.u32("segment value")?;
        let object_count = cursor.count("segment object count", 1_000_000)?;
        cursor.skip(20, "segment state")?;
        let _secondary_count = cursor.u32("segment secondary count")?;
        let type_name = cursor.utf16("segment type name", 4_096)?;
        cursor.skip(8, "segment type state")?;
        let version = cursor.version("segment version")?;
        let _trailing_value = cursor.u32("segment trailing value")?;

        let mut last_node_count = 0u32;
        for _ in 0..object_count {
            cursor.skip(16 + 9 + 16 + 4, "segment object")?;
            last_node_count = cursor.u32("segment object node count")?;
        }
        let node_count = if last_node_count == 0 { 0 } else {
            usize::try_from(last_node_count - 1)
                .map_err(|_| "segment node count exceeds platform range".to_string())?
        };
        if node_count > 1_000_000 {
            return Err(format!("segment node count exceeds 1000000: {node_count}"));
        }
        let node_bytes = node_count.checked_mul(22)
            .ok_or_else(|| "segment node byte length overflow".to_string())?;
        cursor.skip(node_bytes, "segment nodes")?;
        segments.push(RegistrySegment {
            display_name, segment_id, revision_id, type_name, version,
            object_count, node_count,
        });
    }
    cursor.skip(4, "registry state")?;
    let primary_ids = cursor.id_list("primary registry ids", 1_000_000)?;
    let secondary_ids = cursor.id_list("secondary registry ids", 1_000_000)?;
    cursor.finish("RSe segment registry")?;
    Ok(SegmentRegistryHeader { segments, primary_ids, secondary_ids })
}

fn parse_revision_table_header(bytes: &[u8]) -> Result<RevisionTableHeader, String> {
    let mut cursor = ByteCursor::new(bytes);
    let version = cursor.u32("revision table version")?;
    let count = cursor.count("revision count", 1_000_000)?;
    let mut revision_ids = Vec::with_capacity(count);
    for _ in 0..count {
        let id = cursor.array::<16>("revision id")?;
        cursor.skip(4, "revision flags")?;
        let kind = cursor.u16("revision kind")?;
        if kind == u16::MAX {
            let enabled = cursor.take(1, "revision payload selector")?[0] != 0;
            cursor.skip(if enabled { 8 } else { 16 }, "revision payload")?;
        }
        revision_ids.push(id);
    }
    cursor.finish("RSe revision table")?;
    Ok(RevisionTableHeader { version, revision_ids })
}

fn parse_database_stream_header(bytes: &[u8]) -> Result<DatabaseStreamHeader, String> {
    let mut cursor = ByteCursor::new(bytes);
    let id = cursor.array::<16>("RSeDb id")?;
    let schema = cursor.u32("RSeDb schema")?;
    let created_by = cursor.version("RSeDb creation version")?;
    let created_filetime = cursor.u64("RSeDb creation FILETIME")?;
    let saved_by = cursor.version("RSeDb save version")?;
    let saved_filetime = cursor.u64("RSeDb save FILETIME")?;
    let note_units = cursor.u32("RSeDb note length")? as usize;
    if note_units > 65_536 {
        return Err(format!("RSeDb note exceeds 65536 UTF-16 units: {note_units}"));
    }
    let note_bytes = note_units.checked_mul(2)
        .ok_or_else(|| "RSeDb note length overflow".to_string())?;
    let note_data = cursor.take(note_bytes, "RSeDb note")?;
    let words = note_data.chunks_exact(2)
        .map(|pair| u16::from_le_bytes([pair[0], pair[1]]))
        .collect::<Vec<_>>();
    let note = String::from_utf16(&words)
        .map_err(|_| "RSeDb note contains invalid UTF-16".to_string())?;
    cursor.finish("RSeDb")?;
    Ok(DatabaseStreamHeader {
        id, schema, created_by, created_filetime, saved_by, saved_filetime, note,
    })
}

struct ByteCursor<'a> {
    bytes: &'a [u8],
    offset: usize,
}

impl<'a> ByteCursor<'a> {
    fn new(bytes: &'a [u8]) -> Self { Self { bytes, offset: 0 } }

    fn take(&mut self, len: usize, field: &str) -> Result<&'a [u8], String> {
        let end = self.offset.checked_add(len)
            .ok_or_else(|| format!("{field} offset overflow"))?;
        if end > self.bytes.len() {
            return Err(format!("{field} truncated at byte {}", self.offset));
        }
        let value = &self.bytes[self.offset..end];
        self.offset = end;
        Ok(value)
    }

    fn array<const N: usize>(&mut self, field: &str) -> Result<[u8; N], String> {
        self.take(N, field)?.try_into()
            .map_err(|_| format!("{field} has invalid fixed width"))
    }

    fn u16(&mut self, field: &str) -> Result<u16, String> {
        Ok(u16::from_le_bytes(self.array::<2>(field)?))
    }

    fn u32(&mut self, field: &str) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.array::<4>(field)?))
    }

    fn count(&mut self, field: &str, maximum: usize) -> Result<usize, String> {
        let value = usize::try_from(self.u32(field)?)
            .map_err(|_| format!("{field} exceeds platform range"))?;
        if value > maximum {
            return Err(format!("{field} exceeds {maximum}: {value}"));
        }
        Ok(value)
    }

    fn utf16(&mut self, field: &str, maximum: usize) -> Result<String, String> {
        let count = self.count(field, maximum)?;
        let byte_len = count.checked_mul(2)
            .ok_or_else(|| format!("{field} byte length overflow"))?;
        let data = self.take(byte_len, field)?;
        let words = data.chunks_exact(2)
            .map(|pair| u16::from_le_bytes([pair[0], pair[1]]))
            .collect::<Vec<_>>();
        String::from_utf16(&words).map_err(|_| format!("{field} contains invalid UTF-16"))
    }

    fn skip(&mut self, len: usize, field: &str) -> Result<(), String> {
        self.take(len, field).map(|_| ())
    }

    fn id_list(&mut self, field: &str, maximum: usize) -> Result<Vec<[u8; 16]>, String> {
        let count = self.count(field, maximum)?;
        let bytes = count.checked_mul(16)
            .ok_or_else(|| format!("{field} byte length overflow"))?;
        let data = self.take(bytes, field)?;
        data.chunks_exact(16).map(|chunk| {
            chunk.try_into().map_err(|_| format!("{field} contains a truncated id"))
        }).collect()
    }

    fn u64(&mut self, field: &str) -> Result<u64, String> {
        Ok(u64::from_le_bytes(self.array::<8>(field)?))
    }

    fn version(&mut self, field: &str) -> Result<VersionTuple, String> {
        let bytes = self.array::<8>(field)?;
        Ok(VersionTuple {
            revision: bytes[0], minor: bytes[1], major: bytes[2],
            state: bytes[3..8].try_into().expect("fixed 5-byte version state"),
        })
    }

    fn finish(&self, scope: &str) -> Result<(), String> {
        if self.offset == self.bytes.len() { Ok(()) }
        else { Err(format!("{scope} has {} trailing bytes", self.bytes.len() - self.offset)) }
    }
}

fn parse_segment_bulk_header(bytes: &[u8]) -> Result<SegmentBulkHeader, String> {
    if bytes.len() < 18 {
        return Err(format!("RSe bulk envelope 不完整：{} < 18 bytes", bytes.len()));
    }
    let mut prefix = [0u8; 16];
    prefix.copy_from_slice(&bytes[..16]);
    let form = u16::from_le_bytes([bytes[16], bytes[17]]);
    Ok(SegmentBulkHeader {
        prefix,
        form,
        compression_method: (form >> 8) as u8,
    })
}

fn parse_segment_metadata_header(bytes: &[u8]) -> Result<SegmentMetadataHeader, String> {
    if bytes.len() < 4 {
        return Err("RSe metadata marker 长度字段不完整".into());
    }
    let marker_len = u32::from_le_bytes(bytes[0..4].try_into().unwrap()) as usize;
    if marker_len > 256 {
        return Err(format!("RSe metadata marker 超过 256 字节：{marker_len}"));
    }
    let version_offset = 4usize.checked_add(marker_len)
        .ok_or_else(|| "RSe metadata marker 长度溢出".to_string())?;
    let version_end = version_offset.checked_add(2)
        .ok_or_else(|| "RSe metadata version 偏移溢出".to_string())?;
    if bytes.len() < version_end {
        return Err("RSe metadata marker/version 数据不完整".into());
    }
    let marker = std::str::from_utf8(&bytes[4..version_offset])
        .map_err(|_| "RSe metadata marker 不是有效 UTF-8".to_string())?
        .to_owned();
    let version = u16::from_le_bytes(bytes[version_offset..version_end].try_into().unwrap());
    Ok(SegmentMetadataHeader { marker, version })
}

fn direct_rse_child(path: &str) -> Option<&str> {
    let (storage, child) = path.split_once('/')?;
    if !storage.eq_ignore_ascii_case("RSeStorage") || child.is_empty() || child.contains('/') {
        return None;
    }
    Some(child)
}
