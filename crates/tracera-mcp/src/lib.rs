pub use tracera_core::json;
#[cfg(feature = "native")]
pub mod plugins;
#[cfg(feature = "native")]
pub mod sandbox;
#[cfg(feature = "native")]
pub mod server;
pub mod session;

#[cfg(feature = "native")]
pub use plugins::{
    discover_plugins, is_valid_plugin_name, load_manifest_from_dir, PluginHostConfig,
    PluginManifest, SandboxModuleLoader, StdioPluginHost,
};
#[cfg(feature = "native")]
pub use server::{
    run_mcp_stdio, run_mcp_stdio_with_config, run_mcp_stdio_with_log, run_mcp_stdio_with_trace,
};
pub use session::{
    core_spec_text, topic_spec_text, try_topic_spec_text, EvalDelta, EvalStatus, ExportBatchResult,
    ExportKind, ExportTarget, Session, SessionEvalResult,
};
pub use tracera_render::RenderView;
