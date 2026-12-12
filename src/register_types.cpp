#include "register_types.h"

#include <gdextension_interface.h>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/defs.hpp>
#include <godot_cpp/godot.hpp>

#include "example_class.h"
//#include "frame_data.h" 
#include "simulated_entity.h"
#include "tire_model.h"
#include "simulation_scheduler.h"
#include "vehicle_body_t1.h"
#include "tire_model_v2.h"
#include "vehicle_body_t2a.h"
#include "vehicle_body_t2b.h"
#include "vehicle_body_t2c.h"
#include "vehicle_body.h"
#include "vehicle_body_t3.h"
#include "tire_model_v3.h"
#include "tire_model_v4.h"
#include "drivetrain_base.h"
#include "drivetrain_simple.h"
#include "drivetrain_mid.h"
#include "engine_base.h"
#include "engine_simple.h"
#include "engine_phenomenological.h"
#include "chassis_collider.h"
using namespace godot;

void initialize_gdextension_types(ModuleInitializationLevel p_level)
{
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}
	GDREGISTER_CLASS(SimulatedEntity);
	GDREGISTER_ABSTRACT_CLASS(VehicleBody);   // <-- MUST be here
	GDREGISTER_ABSTRACT_CLASS(TireModel);
	GDREGISTER_CLASS(TireModelV1);
	GDREGISTER_CLASS(TireModelV2);
	GDREGISTER_CLASS(VehicleBodyT1);
	GDREGISTER_CLASS(VehicleBodyT2a);
	GDREGISTER_CLASS(VehicleBodyT2b);
	GDREGISTER_CLASS(VehicleBodyT2c);
	GDREGISTER_CLASS(VehicleBodyT3);
	GDREGISTER_CLASS(SimulationScheduler);
	GDREGISTER_CLASS(ExampleClass);
	//GDREGISTER_CLASS(FrameData);// GDREGISTER_CLASS(FrameData);  // excluded from C# bindgen — benchmark class, not needed by frontend
	GDREGISTER_CLASS(TireModelV3);
	GDREGISTER_CLASS(TireModelV4);
	GDREGISTER_ABSTRACT_CLASS(EngineBase);
	GDREGISTER_CLASS(EnginePhenomenological);
	GDREGISTER_CLASS(EngineSimple); //must be before drivetrain
	GDREGISTER_ABSTRACT_CLASS(DrivetrainBase);
	GDREGISTER_CLASS(DrivetrainSimple);
	GDREGISTER_CLASS(DrivetrainMid);
	GDREGISTER_CLASS(ChassisCollider);
	
}

void uninitialize_gdextension_types(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}
}

extern "C"
{
	GDExtensionBool GDE_EXPORT gdext_lab_library_init(GDExtensionInterfaceGetProcAddress p_get_proc_address, GDExtensionClassLibraryPtr p_library, GDExtensionInitialization *r_initialization)
	{
		GDExtensionBinding::InitObject init_obj(p_get_proc_address, p_library, r_initialization);
		init_obj.register_initializer(initialize_gdextension_types);
		init_obj.register_terminator(uninitialize_gdextension_types);
		init_obj.set_minimum_library_initialization_level(MODULE_INITIALIZATION_LEVEL_SCENE);

		return init_obj.init();
	}
}