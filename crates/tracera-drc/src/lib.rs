//! Read-only ERC, pre-layout circuit lint, Union-Find physical copper connectivity,
//! exact-nm DRC, and craftsmanship lint (§5.4).

pub mod circuit_lint;
pub mod connectivity;
pub mod drc;
mod drc_dfm_opt;
mod drc_ee_opt;

pub use circuit_lint::{promote_strict_circuit_errors, run_circuit_lint};
pub use connectivity::{compute_airwires, net_connected_components, net_electrical_path_length_nm};
pub use drc::{verify_board, verify_board_strict, warning_priority};
