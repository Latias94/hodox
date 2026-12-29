use super::*;

#[test]
fn provisional_motion_and_independent_rebase_advance_distinct_pose_ticks() {
    let (mut w, _) = dock(Open);
    let mut tx = w.begin_transaction();
    tx.set_island_pose(SHIP, pose(10., 0.));
    w.publish_provisional(tx).unwrap();
    assert!(w.shift_origin(BASE));
    let saved = w.capture();
    w.cancel_provisional(&w.provisional_token().unwrap())
        .unwrap();
    assert_eq!(w.view().pose_revision(), PoseRevision(1));
    assert_eq!(ship(&w.view()), pose(3., FRAC_PI_4));
    w.restore(&saved);
    let NavPublication { changes, .. } = w
        .finalize_provisional(&w.provisional_token().unwrap())
        .unwrap();
    assert_eq!(changes.pose, PoseRevision(2));
    assert_eq!(w.view().pose_revision(), changes.pose);
    assert_eq!(ship(&w.view()), pose(10., 0.));
    assert_eq!(*w.view().origin(), BASE);
}

#[test]
fn ship_local_link_and_corridor_follow_the_same_rigid_motion() {
    let (mut w, id) = dock(Open);
    let mut tx = w.begin_transaction();
    tx.remove_seam_on_island(SHIP, 3);
    tx.set_link_anchors(
        id,
        IslandLocal {
            island: SHIP,
            point: BOARD,
        },
        IslandLocal {
            island: SHIP,
            point: CABIN,
        },
    );
    w.commit(tx).unwrap();
    let before = w.view();
    let [a, b] = before.link(id).unwrap().points;
    let route = plan(&before, a, b);
    assert_eq!(route.corridor.links().count(), 1);
    let p = pose(100., -FRAC_PI_2);
    let NavPublication { changes, delta } = w.set_island_pose(SHIP, p).unwrap();
    let v = w.view();
    assert!(delta.portals.is_empty());
    assert!(route.corridor.validate(&changes, &v));
    let [a, b] = v.link(id).unwrap().points;
    assert_eq!([a, b], [BOARD, CABIN].map(|x| p.local_to_world(x)));
    let mut steps = Vec::with_capacity(16);
    let mut scratch = QueryScratch::with_capacity(64, 16);
    assert_eq!(
        v.query()
            .pull_funnel(&route.corridor, WORK, &mut scratch, &mut steps),
        Complete
    );
    assert!(
        steps
            .iter()
            .any(|s| matches!(s,NavPathStep::OffMeshLink{start,end,..} if (*start,*end)==(a,b)))
    );
}

#[test]
fn cross_island_cost_updates_only_external_portals() {
    let (mut w, id) = dock(Open);
    w.set_island_pose(SHIP, pose(4., 0.)).unwrap();
    let old = w.view();
    let delta = w.set_island_pose(SHIP, pose(6., 0.)).unwrap().delta;
    let new = w.view();
    assert_eq!(delta.portals.len(), 2);
    for change in delta.portals {
        let PortalChange::Updated(before, after) = change else {
            panic!("{change:?}")
        };
        assert!(matches!(before.id,PortalId::Link(i) if i.link==id));
        assert_eq!(
            (before.id, before.from, before.to),
            (after.id, after.from, after.to)
        );
        assert_ne!(before.stamp, after.stamp);
    }
    assert!(
        new.regional_graph()
            .shares_surface_hierarchy(old.regional_graph())
    );
    assert_eq!(
        old.tiles().shared_leaf_count(new.tiles()),
        old.tiles().leaf_count()
    );
    assert_eq!(
        old.seams().shared_leaf_count(new.seams()),
        old.seams().leaf_count()
    );
}

#[test]
fn logical_restore_preserves_moving_anchors_and_retired_incarnations() {
    let (mut w, id) = dock(Open);
    let mut tx = w.begin_transaction();
    tx.mount_island(IslandId(4), pose(10., 0.));
    w.commit(tx).unwrap();
    let mut tx = w.begin_transaction();
    tx.unmount_island(IslandId(4));
    tx.set_island_pose(SHIP, pose(4., 0.2));
    w.commit(tx).unwrap();
    let mut restored = NavWorld3d::from_logical_state(w.logical_state()).unwrap();
    assert_eq!(restored.digest(), w.digest());
    assert_eq!(restored.view().link(id), w.view().link(id));
    assert_eq!(
        w.set_island_pose(SHIP, pose(6., 0.)),
        restored.set_island_pose(SHIP, pose(6., 0.))
    );
    assert_eq!(restored.digest(), w.digest());
}
