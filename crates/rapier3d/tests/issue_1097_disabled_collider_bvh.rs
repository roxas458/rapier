//! Regression coverage for issue #1097: moving a body after its collider has
//! been disabled must not repeatedly request full BVH refits or break collision
//! detection when the collider is enabled again.

use rapier3d::prelude::*;

struct CollisionWorld {
    bodies: RigidBodySet,
    colliders: ColliderSet,
    islands: IslandManager,
    broad_phase: DefaultBroadPhase,
    narrow_phase: NarrowPhase,
    pipeline: CollisionPipeline,
}

impl CollisionWorld {
    fn new() -> Self {
        Self {
            bodies: RigidBodySet::new(),
            colliders: ColliderSet::new(),
            islands: IslandManager::new(),
            broad_phase: DefaultBroadPhase::new(),
            narrow_phase: NarrowPhase::new(),
            pipeline: CollisionPipeline::new(),
        }
    }

    fn step(&mut self) {
        self.pipeline.step(
            IntegrationParameters::default().prediction_distance(),
            &mut self.islands,
            &mut self.broad_phase,
            &mut self.narrow_phase,
            &mut self.bodies,
            &mut self.colliders,
            &(),
            &(),
        );
    }
}

#[test]
fn moving_body_with_disabled_collider_and_reenabling_it() {
    let mut world = CollisionWorld::new();

    let fixed = world.colliders.insert(
        ColliderBuilder::cuboid(1.0, 1.0, 1.0)
            .active_collision_types(ActiveCollisionTypes::all())
            .translation(Vector::new(0.0, 0.0, 0.0)),
    );

    let body = world.bodies.insert(
        RigidBodyBuilder::kinematic_position_based()
            .translation(Vector::new(0.0, 5.0, 0.0)),
    );
    let collider = world.colliders.insert_with_parent(
        ColliderBuilder::ball(0.5).active_collision_types(ActiveCollisionTypes::all()),
        body,
        &mut world.bodies,
    );

    world.step();

    // Remove the collider's BVH leaf, then keep moving its parent. The body
    // continues to generate modification notifications although its collider
    // is no longer represented in the broad-phase tree.
    world.colliders[collider].set_enabled(false);
    world.step();

    for i in 0..64 {
        let y = if i % 2 == 0 { 6.0 } else { 5.0 };
        world.bodies[body].set_translation(Vector::new(0.0, y, 0.0), true);
        world.step();
    }

    // Re-enabling the collider must insert a fresh leaf and restore pair
    // detection normally.
    world.colliders[collider].set_enabled(true);
    world.bodies[body].set_translation(Vector::new(0.0, 1.2, 0.0), true);
    world.step();

    assert!(world
        .narrow_phase
        .contact_pair(collider, fixed)
        .is_some_and(|pair| pair.has_any_active_contact()));
}
