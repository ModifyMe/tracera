//! Tier 3 zero-dependency Rust plugin traits and data structures (`v2.0`).

use std::collections::BTreeMap;

use crate::board::{BoardState, Component};
use crate::guardrails::CoreError;
use crate::json::Json;
use crate::verify::DrcViolation;

/// Single generated file artifact returned by an `ExportPlugin`.
/// The host validates `rel_path` and performs atomic writes — plugins never touch disk directly.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ExportArtifact {
    pub rel_path: String,
    pub bytes: Vec<u8>,
}

/// Output of a `TransformPlugin` (`transform/apply`), evaluated by the host inside the active
/// `Arc`-CoW transaction so all guardrails, undo/rollback, and DRC invariants apply.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TransformOutput {
    pub trc_delta: String,
    pub notes: Vec<String>,
}

/// Query describing a single placed component for `Model3dProvider::resolve_batch`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Model3dQuery {
    pub key: String,
    pub footprint: String,
    pub mpn: Option<String>,
    pub lcsc: Option<String>,
    pub body_w_nm: i64,
    pub body_h_nm: i64,
}

/// Optional 3D model height / mesh override returned by a `Model3dProvider`.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Model3dOverride {
    pub height_nm: Option<i64>,
    pub gltf_mesh_b64: Option<String>,
}

/// Tier 1 `.trc` library module loader (`use(...)` / `import(...)`).
pub trait ModuleLoader {
    fn load_module(&mut self, spec: &str) -> Result<String, CoreError>;
}

/// Part / footprint provider (`part("lcsc:C14663")`, `part("kicad:...")`).
pub trait FootprintProvider {
    fn name(&self) -> &str;
    fn handles_prefix(&self, prefix: &str) -> bool;
    fn resolve(&mut self, uri: &str, params: &Json) -> Result<Component, CoreError>;
}

/// External or embedded DRC rule pack plugin.
pub trait DrcPlugin {
    fn name(&self) -> &str;
    fn check(&mut self, state: &BoardState, config: &Json) -> Result<Vec<DrcViolation>, CoreError>;
}

/// External or embedded export generator plugin (IPC-D-356A, fab drawings, STEP, glTF, etc.).
pub trait ExportPlugin {
    fn name(&self) -> &str;
    fn supports_format(&self, format: &str) -> bool;
    fn export(
        &mut self,
        state: &BoardState,
        format: &str,
        options: &Json,
    ) -> Result<Vec<ExportArtifact>, CoreError>;
}

/// External or embedded `.trc`-delta transform plugin (BGA fanout, RF via fence, Specctra, etc.).
pub trait TransformPlugin {
    fn name(&self) -> &str;
    fn supports_op(&self, op: &str) -> bool;
    fn apply(
        &mut self,
        state: &BoardState,
        op: &str,
        params: &Json,
    ) -> Result<TransformOutput, CoreError>;
}

/// Optional 3D model batch resolver (for procedural heights or custom glTF meshes).
pub trait Model3dProvider {
    fn name(&self) -> &str;
    fn resolve_batch(
        &mut self,
        queries: &[Model3dQuery],
    ) -> Result<BTreeMap<String, Model3dOverride>, CoreError>;
}
