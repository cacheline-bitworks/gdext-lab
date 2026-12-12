#pragma once

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/classes/box_shape3d.hpp>
#include <godot_cpp/classes/capsule_shape3d.hpp>
#include <godot_cpp/classes/sphere_shape3d.hpp> 
#include <godot_cpp/classes/physics_shape_query_parameters3d.hpp>
#include <godot_cpp/variant/vector3.hpp>
#include <godot_cpp/variant/quaternion.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <vector>

using namespace godot;

namespace godot {
class PhysicsDirectSpaceState3D;
}

struct ChassisContact {
    Vector3 point_world;   // contact point ON the chassis shape (world)
    Vector3 normal_world;  // points from the obstacle TOWARD the chassis
    float   depth;         // TRUE penetration depth in meters (from shape pairs)
    bool    predictive;    // found by sweep-ahead; depth ~ 0, nothing to depenetrate
};

class ChassisCollider : public RefCounted {
    GDCLASS(ChassisCollider, RefCounted)

protected:
    static void _bind_methods();

private:
    Ref<BoxShape3D> m_box_shape;
    Ref<CapsuleShape3D> m_front_bumper;
    Ref<CapsuleShape3D> m_rear_bumper;
    Ref<SphereShape3D> m_roof_sphere;         // Flip assist
    Ref<SphereShape3D> m_corner_spheres[4];   // Wall scrub
    Ref<PhysicsShapeQueryParameters3D> m_query;

    Vector3 m_local_offset_from_cg;
    float m_sphere_radius = 0.4f;
    float m_sphere_x_offset = 1.0f;
    float m_corner_offset_x = 1.0f;
    float m_corner_offset_z = 0.8f;

    // Reused scratch buffer for impulse accumulation (no per-frame allocs).
    std::vector<float> m_accum;

    // Phase A (rest probe at current pose) + Phase B (sweep + re-probe).
    void _probe_shape(PhysicsDirectSpaceState3D *p_space,
                      const Ref<Shape3D> &p_shape,
                      const Vector3 &p_shape_pos,
                      const Basis &p_orient,
                      const Vector3 &p_motion,
                      const Vector3 &p_cg_pos,
                      std::vector<ChassisContact> &r_contacts) const;

    // Distance-merged insert; keeps the deepest of a merged pair.
    static void _add_contact(std::vector<ChassisContact> &r_contacts,
                             const Vector3 &p_point,
                             const Vector3 &p_normal,
                             float p_depth,
                             bool p_predictive);

public:
    ChassisCollider();
    ~ChassisCollider() override = default;

    Vector3 get_half_extents() const { return m_box_shape->get_size() * 0.5f; }
    Vector3 get_local_offset() const { return m_local_offset_from_cg; }

    void setup(const Vector3 &p_half_extents, const Vector3 &p_local_offset);
    void setup_simple(const Vector3 &p_half_extents, const Vector3 &p_local_offset);
    bool m_is_simple = false;

    void query_world(RID p_space_rid, RID p_exclude_rid,
                     const Vector3 &p_cg_pos, const Quaternion &p_orientation,
                     const Vector3 &p_velocity, float p_dt,
                     std::vector<ChassisContact> &r_contacts);

    void resolve_contacts(const std::vector<ChassisContact> &p_contacts,
                          Vector3 &r_velocity, Vector3 &r_angular_velocity,
                          const Vector3 &p_cg_pos, const Quaternion &p_orientation,
                          float p_mass, const Vector3 &p_inv_inertia, float p_friction);

    // RECOMMENDED: split-impulse solve with linear AND angular correction.
    void apply_positional_correction(const std::vector<ChassisContact> &p_contacts,
                                     Vector3 &r_position, Quaternion &r_orientation,
                                     float p_mass, const Vector3 &p_inv_inertia,
                                     float p_dt,
                                     float p_baumgarte, float p_slop, float p_max_push);

    // Legacy linear-only fallback (old call sites still compile).
    void apply_positional_correction(const std::vector<ChassisContact> &p_contacts,
                                     Vector3 &r_position,
                                     float p_baumgarte, float p_slop, float p_max_push);
};