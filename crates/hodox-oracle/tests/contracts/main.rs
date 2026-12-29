//! Regression fixtures for the navigation, compiler and avoidance contracts.
#![forbid(unsafe_code)]

mod allocations;
mod geometry;
mod m1a_surface;
mod m1b_search;
mod m2_dynamic;
mod m3_islands;
mod m4_carve;
mod m7_gate_a;
mod m8_competitor_stress;
mod simulation;
mod v02_acceptance;
mod velocity;
mod wire;

fn resolved_rank<V: hodox::SurfacePoint>(
    view: &hodox::NavView<V>,
    key: hodox::identity::SurfaceKey,
) -> Option<(usize, u32)> {
    let face = view.resolve_surface(key)?;
    let rank = view.tiles().keys().position(|k| *k == key.tile_key())?;
    Some((rank, face.face))
}

fn assert_no_crossings<V: hodox::SurfacePoint>(
    view: &hodox::NavView<V>,
    id: hodox::identity::OffMeshLinkId,
) {
    assert!(view.link(id).is_some());
    assert!(
        !view
            .regional_graph()
            .portals()
            .keys()
            .any(|p| matches!(p,hodox::PortalId::Link(c) if c.link == id))
    );
}
