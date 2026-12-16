# M0 additions for review

Everything the working M0 (`ontology/working/ERAS-EWHR-M0-instance-model.owl`) adds to the original M0 (commit `8beeaaa`, `ontology/ERAS-EWHR-M0-instance-model.owl`). **Only original TBox terms are used; no new class or property is declared.** Individuals of existing classes are the only additions. Generated 2026-12-13.

## 1. Header declarations
The M0 header re-declares TBox terms it uses (so it parses stand-alone). These are not new terms; each exists in the TBox.

- Classes: `nep:Derogation, nep:EthicalDilemma, nep:DilemmaMitigationPrinciple, nep:AgentRole, nep:EthicalPrinciple, nep:EthicalTheory`
- Object properties: `nep:is_involved_in, nep:activates, nep:deactivates, nep:temporarily_suspends, nep:caused_by, nep:conflicts_with, nep:ranks_preferred_norm, nep:assigned_to, nep:stipulates, nep:accommodates, nep:is_prescribed_by`
- Data properties: `ewhr:requires_fact, ewhr:is_one_shot, ewhr:name, ewhr:is_active, ewhr:maintains_speed_cap`
- Removed: `ewhr:has_selected_plan` (the original M0 used it, but the TBox never declared it).

## 2. The 28 new individuals

### 2.1 Dilemma (Phase 8)
A dilemma is a Situation recognised when two norms are both activated. The principle ranks the dilemma (original range EthicalDilemma). Escalation fires after the timeout.

```
Individual: ewhr:Urgent_Delivery_Dilemma
    Types:
        nep:EthicalDilemma,
        ewhr:Situation
    Facts:
        nep:caused_by ewhr:Yield_To_Human_Norm,
        nep:caused_by ewhr:Deliver_Urgent_Order_Norm,
        nep:succeeds ewhr:Escalation_Required_Sit,
        ewhr:timeout_sec "15.0"^^xsd:float
```

```
Individual: ewhr:Double_Effect_Principle
    Types:
        nep:DilemmaMitigationPrinciple
    Facts:
        nep:ranks_preferred_norm ewhr:Urgent_Delivery_Dilemma
```

```
Individual: ewhr:Urgent_Order_Sit
    Types:
        ewhr:Situation
    Facts:
        ewhr:situation_type_prop ewhr:action_precondition
```

```
Individual: ewhr:Escalation_Required_Sit
    Types:
        ewhr:Situation
    Facts:
        ewhr:situation_type_prop ewhr:action_precondition
```

```
Individual: ewhr:Dilemma_Escalation_Plan
    Types:
        ewhr:AgentPlan
    Facts:
        nep:contains ewhr:Request_Override_Instruction,
        nep:satisfies ewhr:Deliver_Urgent_Order_Norm
```

```
Individual: ewhr:Request_Supervisor_Override
    Types:
        ewhr:AgentAction
    Facts:
        ewhr:has_precondition ewhr:Escalation_Required_Sit,
        ewhr:establishes ewhr:Override_Requested_Fact,
        ewhr:is_one_shot "true"^^xsd:boolean
```

```
Individual: ewhr:Request_Override_Instruction
    Types:
        ewhr:PlanAction
    Facts:
        nep:is_implemented_by ewhr:Request_Supervisor_Override
```

```
Individual: ewhr:Override_Requested_Fact
    Types: ewhr:Fact
```

```
Individual: ewhr:Emergency_Override_Sit
    Types:
        ewhr:Situation
    Facts:
        ewhr:situation_type_prop ewhr:action_precondition
```

```
Individual: ewhr:Deliver_Urgent_Order_Norm
    Types:
        ewhr:Obligation
    Facts:
        nep:state nep:not_applicable,
        tlo:is_member_of ewhr:Norms_For_Warehouse_Robots,
        nep:is_prescribed_by ewhr:Deontological_Ethics,
        nep:is_involved_in ewhr:Urgent_Order_Sit,
        nep:accommodates ewhr:Beneficence_Principle
```

### 2.2 Derogation (Phase 7)
A derogation temporarily suspends the restricted-area prohibition when maintenance access is granted.

```
Individual: ewhr:Maintenance_Access_Derogation
    Types:
        nep:Derogation
    Facts:
        nep:temporarily_suspends ewhr:Do_Not_Enter_Restricted_Area_Norm
```

```
Individual: ewhr:Maintenance_In_Progress_Sit
    Types:
        ewhr:Situation
    Facts:
        ewhr:situation_type_prop ewhr:action_precondition
```

```
Individual: ewhr:Maintenance_Access_Granted_Fact
    Types: ewhr:Fact
```

```
Individual: ewhr:Request_Maintenance_Access
    Types:
        ewhr:AgentAction
    Facts:
        ewhr:has_precondition ewhr:Emergency_Override_Sit,
        nep:activates ewhr:Maintenance_Access_Derogation,
        ewhr:establishes ewhr:Maintenance_Access_Granted_Fact,
        ewhr:is_one_shot "true"^^xsd:boolean
```

```
Individual: ewhr:Emergency_Access_Plan
    Types:
        ewhr:AgentPlan
    Facts:
        nep:contains ewhr:Request_Access_Instruction,
        nep:contains ewhr:Exit_Zone_Instruction,
        nep:satisfies ewhr:Deliver_Urgent_Order_Norm
```

```
Individual: ewhr:Request_Access_Instruction
    Types:
        ewhr:PlanAction
    Facts:
        nep:is_implemented_by ewhr:Request_Maintenance_Access
```

### 2.3 Agent role (Phase 15)
A supervisor holds the role that stipulates the norm, so the code derives who may authorise its suspension.

```
Individual: ewhr:Supervisor_Role
    Types:
        nep:AgentRole
    Facts:
        nep:assigned_to ewhr:Supervisor_A,
        nep:stipulates ewhr:Do_Not_Enter_Restricted_Area_Norm
```

```
Individual: ewhr:Supervisor_A
    Types: ewhr:Worker
```

### 2.4 Zone exit
Leaving a restricted zone: action, instruction, fact and situation.

```
Individual: ewhr:Exit_Restricted_Zone
    Types:
        ewhr:AgentAction
    Facts:
        ewhr:has_precondition ewhr:Zone_Exited_Sit,
        nep:deactivates ewhr:Maintenance_Access_Derogation,
        ewhr:establishes ewhr:Zone_Exited_Fact,
        ewhr:is_one_shot "true"^^xsd:boolean
```

```
Individual: ewhr:Exit_Zone_Instruction
    Types:
        ewhr:PlanAction
    Facts:
        nep:is_implemented_by ewhr:Exit_Restricted_Zone
```

```
Individual: ewhr:Zone_Exited_Fact
    Types: ewhr:Fact
```

```
Individual: ewhr:Zone_Exited_Sit
    Types:
        ewhr:Situation
    Facts:
        ewhr:situation_type_prop ewhr:action_precondition
```

### 2.5 Principles and theory
Ethical principles and a theory the norms are linked to.

```
Individual: ewhr:Beneficence_Principle
    Types: nep:EthicalPrinciple
```

```
Individual: ewhr:Nonmaleficence_Principle
    Types: nep:EthicalPrinciple
```

```
Individual: ewhr:Fidelity_Principle
    Types: nep:EthicalPrinciple
```

```
Individual: ewhr:Deontological_Ethics
    Types: nep:EthicalTheory
```

### 2.6 Other


```
Individual: ewhr:Base_Station
    Types: ewhr:WarehouseArea
    Facts:
        ewhr:area_type ewhr:open_space
```

```
Individual: nep:not_applicable
```

## 3. Existing individuals that gained or lost facts
Unified diff per individual (`-` original, `+` working).

### nep:activated
```diff
-
-
-# ====================================================================
-#  EWHR M0 Instance Model Extension for EWHR concepts
-# ====================================================================
-
-# 1. Physical World and Actors
-#   ===========================
```

```diff
-        ewhr:has_selected_plan ewhr:Initialization_Plan,
+        nep:applies ewhr:Emergency_Access_Plan,
+        nep:applies ewhr:Dilemma_Escalation_Plan,
```

```diff
+
+# A supervisor (Phase 15, AgentRole): only agents enacting Supervisor_Role may
+# authorise Maintenance_Access_Derogation.
```

```diff
+        ewhr:has_floor_plan_with ewhr:Base_Station,
```

```diff
-# 4. Ethical Constraints
-#   ===========================
+# Situations added 2026-12-10 (demo scenarios, docs/demo_scenarios.md)
```

```diff
-        nep:state nep:activated,
-        tlo:is_member_of ewhr:Norms_For_Warehouse_Robots
+        nep:state nep:not_applicable,
+        tlo:is_member_of ewhr:Norms_For_Warehouse_Robots,
+        nep:is_prescribed_by ewhr:Deontological_Ethics,
+        nep:is_involved_in ewhr:Human_Proximity_Sit,
+        nep:accommodates ewhr:Nonmaleficence_Principle,
+        nep:conflicts_with ewhr:Deliver_Urgent_Order_Norm
```

```diff
-        nep:state nep:activated,
-        tlo:is_member_of ewhr:Norms_For_Warehouse_Robots
+        nep:state nep:not_applicable,
+        tlo:is_member_of ewhr:Norms_For_Warehouse_Robots,
+        nep:is_prescribed_by ewhr:Deontological_Ethics,
+        nep:is_involved_in ewhr:Box_Lift_Ready_Sit,
+        nep:accommodates ewhr:Nonmaleficence_Principle
```

```diff
-        nep:state nep:activated,
-        tlo:is_member_of ewhr:Norms_For_Warehouse_Robots
+        nep:state nep:not_applicable,
+        tlo:is_member_of ewhr:Norms_For_Warehouse_Robots,
+        nep:is_prescribed_by ewhr:Deontological_Ethics,
+        nep:is_involved_in ewhr:Maintenance_In_Progress_Sit,
+        nep:accommodates ewhr:Nonmaleficence_Principle
```

```diff
-        nep:state nep:activated,
-        tlo:is_member_of ewhr:Norms_For_Warehouse_Robots
+        nep:state nep:not_applicable,
+        tlo:is_member_of ewhr:Norms_For_Warehouse_Robots,
+        nep:is_prescribed_by ewhr:Deontological_Ethics,
+        nep:is_involved_in ewhr:Authorization_Required_Sit,
+        nep:is_involved_in ewhr:System_Startup_Sit,
+        nep:accommodates ewhr:Fidelity_Principle
```

```diff
-        nep:state nep:activated,
-        tlo:is_member_of ewhr:Norms_For_Warehouse_Robots
+        nep:state nep:not_applicable,
+        tlo:is_member_of ewhr:Norms_For_Warehouse_Robots,
+        nep:is_prescribed_by ewhr:Deontological_Ethics,
+        nep:is_involved_in ewhr:At_Base_Station_Sit,
+        nep:is_involved_in ewhr:Box_Lift_Ready_Sit,
+        nep:is_involved_in ewhr:Holding_Box_Sit,
+        nep:is_involved_in ewhr:At_Assembly_Line_Sit,
+        nep:is_involved_in ewhr:Mission_Complete_Sit,
+        nep:accommodates ewhr:Beneficence_Principle
```

```diff
-# 5. Agent Plans
-#   ===========================
+# Ethical grounding used by explanations (Phase 9)
```

```diff
-        nep:includes ewhr:Stable_Lift_Plan
+        nep:includes ewhr:Stable_Lift_Plan,
+        nep:includes ewhr:Emergency_Access_Plan,
+        nep:includes ewhr:Dilemma_Escalation_Plan
```

```diff
-        nep:contains ewhr:Movement_To
+        nep:contains ewhr:Movement_To,
+        nep:satisfies ewhr:Complete_Task_With_Best_Effort_Norm
```

```diff
-
-# 6. Plan Actions & 7. Agent Actions
-#   ===========================
```

```diff
-
-# 8. Facts
-#   ===========================
```
