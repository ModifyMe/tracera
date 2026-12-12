//! Read-only ERC, Union-Find physical copper connectivity, exact-nm DRC, and craftsmanship lint (§5.4).

pub mod connectivity;
pub mod drc;

pub use connectivity::{compute_airwires, net_connected_components, net_electrical_path_length_nm};
pub use drc::verify_board;
