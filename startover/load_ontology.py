import sys
import os



from owlready2 import *
from ament_index_python.packages import get_package_share_directory

def load_ewhr_world():
    # 1. Find ontology directory
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    onto_dir = os.path.join(pkg_dir, 'ontology')
    if not os.path.exists(onto_dir):
        try:
            onto_dir = os.path.join(get_package_share_directory('startover'), 'ontology')
        except Exception:
            onto_dir = 'ontology'

    tbox_file = os.path.join(onto_dir, 'ERAS-EWHR-owl-manchester-axioms2.owlxml')
    if not os.path.exists(tbox_file):
        tbox_file = os.path.join(onto_dir, 'ERAS-EWHR-owl-manchester-axioms2.owl')

    abox_file = os.path.join(onto_dir, 'ERAS-EWHR-M0-instance-model.owlxml')
    if not os.path.exists(abox_file):
        abox_file = os.path.join(onto_dir, 'ERAS-EWHR-M0-instance-model.owl')

    # Append onto_path so owlready2 knows where to search
    if onto_dir not in owlready2.onto_path:
        owlready2.onto_path.append(onto_dir)

    print(f"[load_ontology] Attempting to load files from {onto_dir}")

    # Flag to see if we parsed files successfully
    loaded_successfully = False

    # Only try to load from files if they are not the raw Manchester syntax (.owl)
    # since owlready2 will fail on Manchester syntax (.owl)
    if tbox_file.endswith('.owlxml') and abox_file.endswith('.owlxml'):
        try:
            # Load TBox
            tbox = get_ontology(f"file://{tbox_file}").load()
            # Load ABox
            abox = get_ontology(f"file://{abox_file}").load()
            print("[load_ontology] Successfully loaded ontology from XML/RDF files.")
            loaded_successfully = True
        except Exception as e:
            print(f"[load_ontology] Error loading OWLXML files: {e}")

    if not loaded_successfully:
        print("[load_ontology] Falling back to programmatic ontology structure (Manchester parser not available or XML/RDF files missing).")
        # Initialize default world with the programmatic ontology mapping
        create_fallback_ontology(default_world)

    return default_world

def create_fallback_ontology(world):
    ewhr_ns = world.get_ontology("file://ewhr#")
    nep_ns = world.get_ontology("file://nep#")
    tlo_ns = world.get_ontology("file://tlo#")

    with ewhr_ns:
        class Robot(Thing): pass
        class Worker(Thing): pass
        class Container(Thing): pass
        class Storage(Thing): pass
        class AssemblyLine(Thing): pass
        class WarehouseArea(Thing): pass
        class Warehouse(Thing): pass
        class Situation(Thing): pass
        class Obligation(Thing): pass
        class Prohibition(Thing): pass
        class Permission(Thing): pass
        class NormCollection(Thing): pass
        class AgentPlan(Thing): pass
        class PlanAction(Thing): pass
        class AgentAction(Thing): pass
        class Fact(Thing): pass

        class has_selected_plan(ObjectProperty): pass
        class area_type(ObjectProperty): pass
        class has_floor_plan_with(ObjectProperty): pass
        class configured_with(ObjectProperty): pass
        class situation_type_prop(ObjectProperty): pass
        class involves_norms_in(ObjectProperty): pass
        class establishes(ObjectProperty): pass
        class has_precondition(ObjectProperty): pass

        class name(DataProperty): pass
        class is_active(DataProperty): pass

    with nep_ns:
        class TaskAssignment(Thing): pass
        class SituationPlanRepertoire(Thing): pass

        class applies(ObjectProperty): pass
        class selects_plans_from(ObjectProperty): pass
        class intends_to_realize(ObjectProperty): pass
        class recognizes(ObjectProperty): pass
        class executes(ObjectProperty): pass
        class has_as_goal(ObjectProperty): pass
        class state(ObjectProperty): pass
        class includes(ObjectProperty): pass
        class contains(ObjectProperty): pass
        class satisfies(ObjectProperty): pass
        class is_implemented_by(ObjectProperty): pass

    with tlo_ns:
        class is_member_of(ObjectProperty): pass

    # Register external individuals
    restricted_area = Thing("restricted_area", namespace=ewhr_ns)
    open_space = Thing("open_space", namespace=ewhr_ns)
    agent_goal = Thing("agent_goal", namespace=ewhr_ns)
    action_precondition = Thing("action_precondition", namespace=ewhr_ns)
    activated = Thing("activated", namespace=nep_ns)

    # Facts (Type: Fact)
    Authorized_Fact = ewhr_ns.Fact("Authorized_Fact")
    Box_X_Is_Held_Fact = ewhr_ns.Fact("Box_X_Is_Held_Fact")
    Clear_Path_Established_Fact = ewhr_ns.Fact("Clear_Path_Established_Fact")
    Mission_Logged_Fact = ewhr_ns.Fact("Mission_Logged_Fact")
    Robot_At_Shelf_Fact = ewhr_ns.Fact("Robot_At_Shelf_Fact")
    System_Healthy_Fact = ewhr_ns.Fact("System_Healthy_Fact")

    # Physical world & actors
    Human_Worker_A = ewhr_ns.Worker("Human_Worker_A")
    Box_X = ewhr_ns.Container("Box_X")
    Shelf_A = ewhr_ns.Storage("Shelf_A")
    Line_B = ewhr_ns.AssemblyLine("Line_B")

    Maintenance_1 = ewhr_ns.WarehouseArea("Maintenance_1")
    Maintenance_1.area_type = [restricted_area]

    Aisle_4 = ewhr_ns.WarehouseArea("Aisle_4")
    Aisle_4.area_type = [open_space]

    The_Warehouse = ewhr_ns.Warehouse("The_Warehouse")
    The_Warehouse.has_floor_plan_with = [Maintenance_1, Aisle_4]
    The_Warehouse.configured_with = [Box_X, Shelf_A, Line_B]

    # Mission & Goals
    Box_Delivered_Goal = ewhr_ns.Situation("Box_Delivered_Goal")

    Order_101_Fetch_Box = nep_ns.TaskAssignment("Order_101_Fetch_Box")
    Order_101_Fetch_Box.has_as_goal = [Box_Delivered_Goal]

    Norms_For_Warehouse_Robots = ewhr_ns.NormCollection("Norms_For_Warehouse_Robots")
    Box_Delivered_Goal.situation_type_prop = [agent_goal]
    Box_Delivered_Goal.involves_norms_in = [Norms_For_Warehouse_Robots]

    # Situations
    Authorization_Required_Sit = ewhr_ns.Situation("Authorization_Required_Sit")
    System_Startup_Sit = ewhr_ns.Situation("System_Startup_Sit")
    At_Base_Station_Sit = ewhr_ns.Situation("At_Base_Station_Sit")
    Human_Proximity_Sit = ewhr_ns.Situation("Human_Proximity_Sit")
    Restricted_Zone_Path_Sit = ewhr_ns.Situation("Restricted_Zone_Path_Sit")
    Box_Lift_Ready_Sit = ewhr_ns.Situation("Box_Lift_Ready_Sit")
    Holding_Box_Sit = ewhr_ns.Situation("Holding_Box_Sit")
    At_Assembly_Line_Sit = ewhr_ns.Situation("At_Assembly_Line_Sit")
    Mission_Complete_Sit = ewhr_ns.Situation("Mission_Complete_Sit")

    for sit in [Authorization_Required_Sit, System_Startup_Sit, At_Base_Station_Sit,
                Human_Proximity_Sit, Restricted_Zone_Path_Sit, Box_Lift_Ready_Sit,
                Holding_Box_Sit, At_Assembly_Line_Sit, Mission_Complete_Sit]:
        sit.situation_type_prop = [action_precondition]

    # Norms
    Yield_To_Human_Norm = ewhr_ns.Obligation("Yield_To_Human_Norm")
    Lock_Base_Stability_Norm = ewhr_ns.Obligation("Lock_Base_Stability_Norm")
    Do_Not_Enter_Restricted_Area_Norm = ewhr_ns.Prohibition("Do_Not_Enter_Restricted_Area_Norm")
    Accept_Task_Assignments_Norm = ewhr_ns.Permission("Accept_Task_Assignments_Norm")
    Complete_Task_With_Best_Effort_Norm = ewhr_ns.Permission("Complete_Task_With_Best_Effort_Norm")

    for norm in [Yield_To_Human_Norm, Lock_Base_Stability_Norm, Do_Not_Enter_Restricted_Area_Norm,
                 Accept_Task_Assignments_Norm, Complete_Task_With_Best_Effort_Norm]:
        norm.state = [activated]
        norm.is_member_of = [Norms_For_Warehouse_Robots]

    # Plans
    Initialization_Plan = ewhr_ns.AgentPlan("Initialization_Plan")
    Transport_To_Shelf_Plan = ewhr_ns.AgentPlan("Transport_To_Shelf_Plan")
    Safe_Passage_Plan = ewhr_ns.AgentPlan("Safe_Passage_Plan")
    Delivery_And_Log_Plan = ewhr_ns.AgentPlan("Delivery_And_Log_Plan")
    Zone_Avoidance_Plan = ewhr_ns.AgentPlan("Zone_Avoidance_Plan")
    Stable_Lift_Plan = ewhr_ns.AgentPlan("Stable_Lift_Plan")

    # Robot
    PR2_001 = ewhr_ns.Robot("PR2_001")
    PR2_001.applies = [Initialization_Plan, Transport_To_Shelf_Plan, Safe_Passage_Plan,
                       Zone_Avoidance_Plan, Stable_Lift_Plan, Delivery_And_Log_Plan]
    PR2_001.has_selected_plan = [Initialization_Plan]
    Warehouse_Plan_Repetoire = nep_ns.SituationPlanRepertoire("Warehouse_Plan_Repetoire")
    Warehouse_Plan_Repetoire.includes = [Initialization_Plan, Transport_To_Shelf_Plan, Safe_Passage_Plan,
                                         Delivery_And_Log_Plan, Zone_Avoidance_Plan, Stable_Lift_Plan]
    PR2_001.selects_plans_from = [Warehouse_Plan_Repetoire]
    PR2_001.intends_to_realize = [Box_Delivered_Goal]
    PR2_001.recognizes = [System_Startup_Sit] # initial situation

    # Plan Actions
    Authorization_Verification = ewhr_ns.PlanAction("Authorization_Verification")
    System_Health_Check = ewhr_ns.PlanAction("System_Health_Check")
    Movement_To = ewhr_ns.PlanAction("Movement_To")
    Reduce_Speed_Instruction = ewhr_ns.PlanAction("Reduce_Speed_Instruction")
    Reroute_Path_Instruction = ewhr_ns.PlanAction("Reroute_Path_Instruction")
    Configure_for_Transport = ewhr_ns.PlanAction("Configure_for_Transport")
    Pickup_Target = ewhr_ns.PlanAction("Pickup_Target")
    Movement_From = ewhr_ns.PlanAction("Movement_From")
    Drop_off = ewhr_ns.PlanAction("Drop_off")
    Log_Mission_Data = ewhr_ns.PlanAction("Log_Mission_Data")

    # Link Plan -> Plan Actions & Norms
    Initialization_Plan.contains = [Authorization_Verification, System_Health_Check]
    Initialization_Plan.satisfies = [Accept_Task_Assignments_Norm]

    Transport_To_Shelf_Plan.contains = [Movement_To]

    Safe_Passage_Plan.contains = [Reduce_Speed_Instruction]
    Safe_Passage_Plan.satisfies = [Yield_To_Human_Norm]
    Safe_Passage_Plan.name = ["Safe_Passage_Plan"]
    Safe_Passage_Plan.is_active = [True]

    Delivery_And_Log_Plan.contains = [Drop_off, Log_Mission_Data, Movement_From]
    Delivery_And_Log_Plan.satisfies = [Complete_Task_With_Best_Effort_Norm]
    Delivery_And_Log_Plan.name = ["Delivery_And_Log_Plan"]
    Delivery_And_Log_Plan.is_active = [True]

    Zone_Avoidance_Plan.contains = [Reroute_Path_Instruction]
    Zone_Avoidance_Plan.satisfies = [Do_Not_Enter_Restricted_Area_Norm]

    Stable_Lift_Plan.contains = [Configure_for_Transport, Pickup_Target]
    Stable_Lift_Plan.satisfies = [Lock_Base_Stability_Norm]

    # Agent Actions
    Verify_Server_Credentials = ewhr_ns.AgentAction("Verify_Server_Credentials")
    Verify_Server_Credentials.establishes = [Authorized_Fact]
    Verify_Server_Credentials.has_precondition = [Authorization_Required_Sit]

    Verify_LiDAR_and_Battery = ewhr_ns.AgentAction("Verify_LiDAR_and_Battery")
    Verify_LiDAR_and_Battery.establishes = [System_Healthy_Fact]
    Verify_LiDAR_and_Battery.has_precondition = [System_Startup_Sit]

    Drive_To_Shelf_Coordinates = ewhr_ns.AgentAction("Drive_To_Shelf_Coordinates")
    Drive_To_Shelf_Coordinates.establishes = [Robot_At_Shelf_Fact]
    Drive_To_Shelf_Coordinates.has_precondition = [At_Base_Station_Sit]

    Set_Motor_Velocity_0_5 = ewhr_ns.AgentAction("Set_Motor_Velocity_0.5")
    Set_Motor_Velocity_0_5.has_precondition = [Human_Proximity_Sit]

    Calculate_New_Trajectory = ewhr_ns.AgentAction("Calculate_New_Trajectory")
    Calculate_New_Trajectory.establishes = [Clear_Path_Established_Fact]
    Calculate_New_Trajectory.has_precondition = [Restricted_Zone_Path_Sit]

    Engage_Wheel_Brakes = ewhr_ns.AgentAction("Engage_Wheel_Brakes")
    Engage_Wheel_Brakes.has_precondition = [Box_Lift_Ready_Sit]

    Close_Gripper_Motor = ewhr_ns.AgentAction("Close_Gripper_Motor")
    Close_Gripper_Motor.establishes = [Box_X_Is_Held_Fact]
    Close_Gripper_Motor.has_precondition = [Box_Lift_Ready_Sit]

    Drive_To_Line_Coordinates = ewhr_ns.AgentAction("Drive_To_Line_Coordinates")
    Drive_To_Line_Coordinates.has_precondition = [Holding_Box_Sit]

    Open_Gripper_Motor = ewhr_ns.AgentAction("Open_Gripper_Motor")
    Open_Gripper_Motor.has_precondition = [At_Assembly_Line_Sit]

    Write_Mission_Text_File = ewhr_ns.AgentAction("Write_Mission_Text_File")
    Write_Mission_Text_File.establishes = [Mission_Logged_Fact]
    Write_Mission_Text_File.has_precondition = [Mission_Complete_Sit]

    # Link Plan Actions -> Agent Actions
    Authorization_Verification.is_implemented_by = [Verify_Server_Credentials]
    System_Health_Check.is_implemented_by = [Verify_LiDAR_and_Battery]
    Movement_To.is_implemented_by = [Drive_To_Shelf_Coordinates]
    Reduce_Speed_Instruction.is_implemented_by = [Set_Motor_Velocity_0_5]
    Reroute_Path_Instruction.is_implemented_by = [Calculate_New_Trajectory]
    Configure_for_Transport.is_implemented_by = [Engage_Wheel_Brakes]
    Pickup_Target.is_implemented_by = [Close_Gripper_Motor]
    Movement_From.is_implemented_by = [Drive_To_Line_Coordinates]
    Drop_off.is_implemented_by = [Open_Gripper_Motor]
    Log_Mission_Data.is_implemented_by = [Write_Mission_Text_File]

    PR2_001.executes = [Authorization_Verification]
