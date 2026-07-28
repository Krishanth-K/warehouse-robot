# Ontology Audit: Symbol Resolution & Missing Individuals Report

## Overview
During runtime execution of `ontology_node.py`, the following warning log was emitted:
```
[ontology_node]: Situation Server_Credentials_Unverified_Sit not found in ontology.
```
This document details the root cause analysis, an audit of the loaded OWL instance model (`ERAS-EWHR-M0-instance-model.owl`), and the mapping resolution implemented across the ROS 2 nodes.

---

## 1. Root Cause Analysis

In `situation_node.py`, informal situation string identifiers (e.g., `Server_Credentials_Unverified_Sit`) were published onto `/active_situation`. 

When [`ontology_node.py`](file:///home/jaikrrishs/Desktop/warehouse-robot/startover/ontology_node.py) attempted an IRI lookup via `self.world.search(iri="*Server_Credentials_Unverified_Sit")`, `owlready2` returned an empty list because the underlying OWL ABox uses formalized Manchester Syntax individuals.

---

## 2. Canonical OWL ABox Individual Audit (`ERAS-EWHR-M0-instance-model.owl`)

The exact Situation individuals, AgentAction individuals, and established Facts present in the ontology are:

| Informal / Web UI Name | Canonical OWL ABox Situation | Triggers AgentAction | Establishes Fact |
| :--- | :--- | :--- | :--- |
| **Server Credentials Check** | `ewhr:Authorization_Required_Sit` | `ewhr:Verify_Server_Credentials` | `ewhr:Authorized_Fact` |
| **System & Sensor Check** | `ewhr:System_Startup_Sit` | `ewhr:Verify_LiDAR_and_Battery` | `ewhr:System_Healthy_Fact` |
| **Base Navigation** | `ewhr:At_Base_Station_Sit` | `ewhr:Drive_To_Shelf_Coordinates` | `ewhr:Robot_At_Shelf_Fact` |
| **Human Proximity** | `ewhr:Human_Proximity_Sit` | `ewhr:Set_Motor_Velocity_0.5` | *(Speed Limit Cap)* |
| **Restricted Zone Obstacle** | `ewhr:Restricted_Zone_Path_Sit` | `ewhr:Calculate_New_Trajectory` | `ewhr:Clear_Path_Established_Fact` |
| **Assembly Line Transit** | `ewhr:At_Assembly_Line_Sit` | `ewhr:Drive_To_Line_Coordinates` | `ewhr:Box_X_Is_Held_Fact` |
| **Mission Completion** | `ewhr:Mission_Complete_Sit` | `ewhr:Write_Mission_Text_File` | `ewhr:Mission_Logged_Fact` |

---

## 3. Implemented Resolution

1. **Aligned Situation Resolution**: Updated [`situation_node.py`](file:///home/jaikrrishs/Desktop/warehouse-robot/startover/situation_node.py) to publish canonical OWL situation IRIs (`Authorization_Required_Sit`, `System_Startup_Sit`, `At_Base_Station_Sit`, `Human_Proximity_Sit`).
2. **Continuous Safe Random Navigation**: Once initial checks (`Authorization_Required_Sit` and `System_Startup_Sit`) complete, the robot continuously generates random, collision-free waypoints within the warehouse map.
3. **Obstacle Avoidance**: Nav2 global/local costmaps and the ROS 2 `collision_monitor` ensure the robot navigates smoothly without colliding with any shelves or obstacles.
