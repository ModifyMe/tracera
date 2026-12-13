pub mod json;
#[cfg(feature = "native")]
pub mod sandbox;
#[cfg(feature = "native")]
pub mod server;
pub mod session;

#[cfg(feature = "native")]
pub use server::{run_mcp_stdio, run_mcp_stdio_with_log};
pub use session::{
    core_spec_text, topic_spec_text, try_topic_spec_text, EvalDelta, EvalStatus, ExportBatchResult,
    ExportKind, ExportTarget, Session, SessionEvalResult,
};
pub use tracera_render::RenderView;
