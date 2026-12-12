#include "chassis_collider.h"
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/physics_direct_space_state3d.hpp>
#include <godot_cpp/classes/shape3d.hpp>
#include <godot_cpp/core/math.hpp>



void ChassisCollider::_bind_methods() {}

ChassisCollider::ChassisCollider() {
    m_box_shape.instantiate();
    m_front_bumper.instantiate();
    m_rear_bumper.instantiate();
    m_roof_sphere.instantiate();
    for (int i = 0; i < 4; i++) m_corner_spheres[i].instantiate();
    m_query.instantiate();

    m_query->set_collision_mask(1);        // layer 1 = static world
    m_query->set_collide_with_bodies(true);
    m_query->set_collide_with_areas(false);
}

void ChassisCollider::setup_simple(const Vector3 &p_half_extents, const Vector3 &p_local_offset) {
    m_box_shape->set_size(p_half_extents * 2.0f);
    m_local_offset_from_cg = p_local_offset;
    m_is_simple = true;
}

void ChassisCollider::setup(const Vector3 &p_half_extents, const Vector3 &p_local_offset) {
    m_is_simple = false;
    m_box_shape->set_size(p_half_extents * 2.0f);
    m_local_offset_from_cg = p_local_offset;

    // A bumper is a capsule laid horizontally. The radius is the thickness
    // (height) of the bumper. The height (length) is the car's width.
    float bumper_radius = p_half_extents.y * 0.8f; // Slightly thinner than the box
    float bumper_length = MAX((p_half_extents.z * 2.0f) - (bumper_radius * 2.0f), 0.1f);
    
    m_front_bumper->set_radius(bumper_radius);
    m_front_bumper->set_height(bumper_length);
    m_rear_bumper->set_radius(bumper_radius);
    m_rear_bumper->set_height(bumper_length);

    // Protrude slightly past the front and rear of the main box
    m_sphere_x_offset = p_half_extents.x + (bumper_radius * 0.2f);

    // Roof Sphere for flipping (radius is half the car's width)
    m_roof_sphere->set_radius(p_half_extents.z * 0.8f);

    // Corner Spheres for scrubbing walls
    float corner_radius = p_half_extents.y * 0.5f; // Small spheres
    for (int i = 0; i < 4; i++) {
        m_corner_spheres[i]->set_radius(corner_radius);
    }
    m_corner_offset_x = p_half_extents.x - corner_radius;
    m_corner_offset_z = p_half_extents.z - corner_radius;
}

void ChassisCollider::_add_contact(std::vector<ChassisContact> &r_contacts,
                                   const Vector3 &p_point,
                                   const Vector3 &p_normal,
                                   float p_depth,
                                   bool p_predictive) {
    if (r_contacts.size() >= 24) return;

    // Merge duplicates: box nose + bumper sphere reporting the same wall.
    // Raw distance fails here (points sit ~0.2 m apart ALONG the normal),
    // so test normal/tangential separation instead.
    for (ChassisContact &c : r_contacts) {
        const Vector3 d = c.point_world - p_point;
        const float dn = d.dot(c.normal_world);
        const Vector3 dt = d - c.normal_world * dn;
        if (Math::abs(dn) < 0.3f && dt.length_squared() < 0.03f &&
            c.normal_world.dot(p_normal) > 0.85f) {
            if (p_depth > c.depth) {
                c.point_world = p_point;
                c.depth = p_depth;
                c.predictive = c.predictive && p_predictive; // real beats predictive
            }
            return;
        }
    }

    ChassisContact c;
    c.point_world = p_point;
    c.normal_world = p_normal;
    c.depth = p_depth;
    c.predictive = p_predictive;
    r_contacts.push_back(c);
}

void ChassisCollider::_probe_shape(PhysicsDirectSpaceState3D *p_space,
                                   const Ref<Shape3D> &p_shape,
                                   const Vector3 &p_shape_pos,
                                   const Basis &p_orient,
                                   const Vector3 &p_motion,
                                   const Vector3 &p_cg_pos,
                                   std::vector<ChassisContact> &r_contacts) const {
    // ---------------------------------------------------------------
    // Phase A: rest probe at the CURRENT pose.
    // Catches resting contact AND penetration that already happened —
    // cast_motion is documented blind to shapes it starts inside.
    // ---------------------------------------------------------------
    m_query->set_shape(p_shape);
    m_query->set_transform(Transform3D(p_orient, p_shape_pos));
    m_query->set_motion(Vector3(0, 0, 0)); // rest/collide queries ignore motion anyway

    Dictionary rest = p_space->get_rest_info(m_query);
    if (rest.size() > 0) {
        const Vector3 rest_normal = ((Vector3)rest["normal"]).normalized();
        if (rest_normal.length_squared() > 0.5f) {
            const Array pairs = p_space->collide_shape(m_query, 16);
            const int pair_count = (int)pairs.size() / 2;
            for (int i = 0; i < pair_count; ++i) {
                const Vector3 on_shape    = pairs[i * 2];      // on OUR shape
                const Vector3 on_collider = pairs[i * 2 + 1];  // on the world
                const float depth = (on_shape - on_collider).length();

                Vector3 n = rest_normal; // already points away from obstacle, toward us
                if (n.dot(p_cg_pos - on_shape) < 0.0f) n = -n; // deep-embed safety flip

                _add_contact(r_contacts, on_shape, n, depth, false);
            }
        }
    }

    // ---------------------------------------------------------------
    // Phase B: predictive sweep along this frame's motion.
    // cast_motion says WHERE; we re-pose there and pull real points/normal.
    // ---------------------------------------------------------------
    if (p_motion.length_squared() < 1e-10f) return;

    m_query->set_motion(p_motion);
    const PackedFloat32Array fractions = p_space->cast_motion(m_query);
    if (fractions.size() < 2) return;          // empty array = fully blocked, don't index blindly

    const float safe = fractions[0];
    if (safe >= 1.0f) return;

    m_query->set_transform(Transform3D(p_orient, p_shape_pos + p_motion * safe));
    m_query->set_motion(Vector3(0, 0, 0));

    rest = p_space->get_rest_info(m_query);
    if (rest.size() > 0) {
        const Vector3 rest_normal = ((Vector3)rest["normal"]).normalized();
        if (rest_normal.length_squared() > 0.5f) {
            const Array pairs = p_space->collide_shape(m_query, 16);
            const int pair_count = (int)pairs.size() / 2;
            for (int i = 0; i < pair_count; ++i) {
                const Vector3 on_shape    = pairs[i * 2];
                const Vector3 on_collider = pairs[i * 2 + 1];
                const float depth = (on_shape - on_collider).length();

                Vector3 n = rest_normal;
                if (n.dot(p_cg_pos - on_shape) < 0.0f) n = -n;

                _add_contact(r_contacts, on_shape, n, depth, true);
            }
        }
    }
}

void ChassisCollider::query_world(RID p_space_rid, RID p_exclude_rid,
                                  const Vector3 &p_cg_pos, const Quaternion &p_orientation,
                                  const Vector3 &p_velocity, float p_dt,
                                  std::vector<ChassisContact> &r_contacts) {
    r_contacts.clear();
    if (!p_space_rid.is_valid() || p_dt <= 0.0f) return;

    PhysicsDirectSpaceState3D *space =
            PhysicsServer3D::get_singleton()->space_get_direct_state(p_space_rid);
    if (!space) return;

    const Basis orient(p_orientation);
    const Vector3 box_world_pos = p_cg_pos + orient.xform(m_local_offset_from_cg);
    const Vector3 motion = p_velocity * p_dt;

    TypedArray<RID> exclude;
    if (p_exclude_rid.is_valid()) exclude.append(p_exclude_rid);
    m_query->set_exclude(exclude);

    _probe_shape(space, m_box_shape, box_world_pos, orient, motion, p_cg_pos, r_contacts);

    if (m_is_simple) return; // Skip bumpers/spheres for T1/T2a

    // Rotate the capsules 90 degrees around the X-axis so they point along the Z-axis (car width)
    Basis bumper_orient = orient * Basis(Vector3(1, 0, 0), Math::deg_to_rad(90.0f));

    const Vector3 x_axis = orient.xform(Vector3(m_sphere_x_offset, 0, 0));
    
    _probe_shape(space, m_front_bumper, box_world_pos + x_axis, bumper_orient, motion, p_cg_pos, r_contacts);
    _probe_shape(space, m_rear_bumper,  box_world_pos - x_axis, bumper_orient, motion, p_cg_pos, r_contacts);

    // 2. Roof Sphere (assists with flipping)
    const float box_half_height = m_box_shape->get_size().y * 0.5f;
    const Vector3 roof_pos = box_world_pos + orient.xform(Vector3(0, box_half_height * 0.8f, 0));
    _probe_shape(space, m_roof_sphere, roof_pos, orient, motion, p_cg_pos, r_contacts);

    // 3. Corner Spheres (for wall scrubbing)
    Vector3 corner_offsets[4] = {
        Vector3( m_corner_offset_x, 0,  m_corner_offset_z), // FL
        Vector3( m_corner_offset_x, 0, -m_corner_offset_z), // FR
        Vector3(-m_corner_offset_x, 0,  m_corner_offset_z), // RL
        Vector3(-m_corner_offset_x, 0, -m_corner_offset_z)  // RR
    };

    for (int i = 0; i < 4; i++) {
        Vector3 corner_pos = box_world_pos + orient.xform(corner_offsets[i]);
        _probe_shape(space, m_corner_spheres[i], corner_pos, orient, motion, p_cg_pos, r_contacts);
    }
}

void ChassisCollider::resolve_contacts(const std::vector<ChassisContact> &p_contacts,
                                       Vector3 &r_velocity, Vector3 &r_angular_velocity,
                                       const Vector3 &p_cg_pos, const Quaternion &p_orientation,
                                       float p_mass, const Vector3 &p_inv_inertia, float p_friction) {
    const int n = (int)p_contacts.size();
    if (n == 0) return;

    constexpr int ITERATIONS = 3;
    const float inv_mass = 1.0f / p_mass;
    const Basis orient(p_orientation);
    const Basis inv_orient = orient.inverse();

    m_accum.assign(n, 0.0f); // per-contact accumulated normal impulse

    for (int iter = 0; iter < ITERATIONS; ++iter) {
        for (int i = 0; i < n; ++i) {
            const ChassisContact &c = p_contacts[i];
            const Vector3 r = c.point_world - p_cg_pos;

            // ---- Normal impulse, accumulated across iterations ----
            const Vector3 omega_w = orient.xform(r_angular_velocity);
            const Vector3 v = r_velocity + omega_w.cross(r);
            const float vn = v.dot(c.normal_world);

            if (vn < 0.0f) {
                const Vector3 rxn = r.cross(c.normal_world);
                const Vector3 rxn_b = inv_orient.xform(rxn);
                const float kn = inv_mass + rxn_b.dot(p_inv_inertia * rxn_b);

                float j = -vn / kn;
                const float old = m_accum[i];
                m_accum[i] = MAX(old + j, 0.0f); // never accumulate pull INTO the wall
                j = m_accum[i] - old;

                const Vector3 imp = c.normal_world * j;
                r_velocity += imp * inv_mass;
                r_angular_velocity += p_inv_inertia * inv_orient.xform(r.cross(imp));
            }

            // ---- Coulomb friction, clamped by ACCUMULATED normal impulse ----
            const Vector3 omega2 = orient.xform(r_angular_velocity);
            const Vector3 v2 = r_velocity + omega2.cross(r);
            Vector3 vt = v2 - c.normal_world * v2.dot(c.normal_world);
            const float vt_len = vt.length();

            constexpr float FRICTION_EPS = 0.05f;
            if (vt_len > FRICTION_EPS) {
                vt /= vt_len;
                const Vector3 rxt = r.cross(vt);
                const Vector3 rxt_b = inv_orient.xform(rxt);
                const float kt = inv_mass + rxt_b.dot(p_inv_inertia * rxt_b);

                float jt = -vt_len / kt;
                
                // Use the standard chassis friction. The "soap" effect was
                // caused by zeroing this out on flat ground/roofs.
                const float max_f = p_friction * m_accum[i];
                jt = CLAMP(jt, -max_f, max_f);

                const Vector3 f_imp = vt * jt;
                r_velocity += f_imp * inv_mass;
                r_angular_velocity += p_inv_inertia * inv_orient.xform(r.cross(f_imp));
            }
        }
    }
}

void ChassisCollider::apply_positional_correction(const std::vector<ChassisContact> &p_contacts,
                                                Vector3 &r_position, Quaternion &r_orientation,
                                                float p_mass, const Vector3 &p_inv_inertia,
                                                float p_dt,
                                                float p_baumgarte, float p_slop, float p_max_push) {
    const int n = (int)p_contacts.size();
    if (n == 0 || p_dt <= 0.0f) return;

    const float inv_mass = 1.0f / p_mass;
    const Basis orient(r_orientation);
    const Basis inv_orient = orient.inverse();

    // Split impulse: solve penetration with pseudo-velocities. Opposing
    // contacts resolve through effective mass instead of cancelling in an
    // average — this is what unwedges a nose-first car.
    Vector3 pv(0, 0, 0); // pseudo linear velocity (world)
    Vector3 pw(0, 0, 0); // pseudo angular velocity (body frame)

    m_accum.assign(n, 0.0f);

    for (int iter = 0; iter < 2; ++iter) {
        for (int i = 0; i < n; ++i) {
            const ChassisContact &c = p_contacts[i];
            if (c.depth <= p_slop) continue; // predictive contacts have ~0 depth

            const Vector3 r = c.point_world - r_position;
            const Vector3 omega_w = orient.xform(pw);
            const Vector3 v = pv + omega_w.cross(r);
            const float vn = v.dot(c.normal_world);

            // Baumgarte target expressed as a pseudo separating velocity.
            const float target = (c.depth - p_slop) * p_baumgarte / p_dt;

            const Vector3 rxn = r.cross(c.normal_world);
            const Vector3 rxn_b = inv_orient.xform(rxn);
            const float kn = inv_mass + rxn_b.dot(p_inv_inertia * rxn_b);

            float j = (target - vn) / kn;
            const float old = m_accum[i];
            m_accum[i] = MAX(old + j, 0.0f);
            j = m_accum[i] - old;

            const Vector3 imp = c.normal_world * j;
            pv += imp * inv_mass;
            pw += p_inv_inertia * inv_orient.xform(r.cross(imp));
        }
    }

    // Integrate pseudo-velocities into a capped real displacement.
    Vector3 dp = pv * p_dt;
    const float lin = dp.length();
    if (lin > p_max_push) dp *= (p_max_push / lin);
    r_position += dp;

    const  float MAX_TILT = Math::deg_to_rad(8.0f); // rad per frame
    Vector3 drot_body = pw * p_dt;
    float ang = drot_body.length();
    if (ang > 1e-7f) {
        if (ang > MAX_TILT) {
            drot_body *= (MAX_TILT / ang);
            ang = MAX_TILT;
        }
        const Quaternion dq(drot_body / ang, ang);
        r_orientation = (r_orientation * dq).normalized();
    }
}

void ChassisCollider::apply_positional_correction(const std::vector<ChassisContact> &p_contacts,
                                                Vector3 &r_position,
                                                float p_baumgarte, float p_slop, float p_max_push) {
    // Legacy path: per-contact clamp, then SUMMED (never averaged — averaging
    // is what deadlocked wedged cars in the old build).
    Vector3 total(0, 0, 0);
    for (const ChassisContact &c : p_contacts) {
        if (c.depth <= p_slop) continue;
        total += c.normal_world * MIN((c.depth - p_slop) * p_baumgarte, p_max_push);
    }
    r_position += total;
}