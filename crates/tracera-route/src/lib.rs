//! 2-Layer Plane-Preserving Hybrid-EDF PathFinder Router, Octilinear Meandering,
//! Drilled-Junction Teardrops & 4-Step i_overlay Copper Pours (§5.3, v2.1).

mod incremental;
pub mod meander;
pub mod pours;
pub mod router;
pub mod teardrops;

pub use meander::match_diff_pair_lengths;
pub use pours::{
    materialize_pours, materialize_pours_traced, pour_fill_regions, stitch_vias,
    stitch_vias_traced, subtract_panel_drills_from_pours,
};
pub use router::{autoroute_board, autoroute_board_traced};
pub use teardrops::materialize_teardrops;
