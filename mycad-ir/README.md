# MYcad IR (standalone draft)

This directory contains the first implementation of MYcad's format-neutral,
in-memory document model.

## Scope

- Represent document metadata, assembly/tree nodes, transforms, geometry,
  materials, source identities, and typed properties.
- Preserve source hierarchy and repeated instances without flattening them.
- Validate references and triangle-mesh integrity at the IR boundary.
- Keep the crate independent from the application, OCCT bindings, importer
  crates, databases, and on-disk cache formats.

## Deliberately not integrated

This crate is intentionally **not** listed in the root Cargo workspace and is
not referenced by the application or any importer yet. It can be developed
and checked independently from the existing MYcad build.

## Initial geometry model

Triangle meshes are represented with indexed positions, optional vertex
normals, per-triangle source-face identifiers, and optional material indices.
The document tree refers to geometry by ID, allowing repeated component
instances to share one geometry definition while retaining distinct transforms.

Exact B-Rep ownership and OCCT handle lifetime will be designed in a later
stage; this draft does not serialize geometry and does not introduce a cache.
