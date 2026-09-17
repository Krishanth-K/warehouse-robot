#!/usr/bin/env python3
import sys
import os
import json

# Fallback paths for owlready2
try:
    import owlready2
except ImportError:
    home = os.path.expanduser('~')
    for p in [
        os.path.join(home, '.pyenv/versions/3.11.0/envs/ros-venv/lib/python3.11/site-packages'),
        os.path.join(home, '.pyenv/versions/webots-venv/lib/python3.11/site-packages'),
    ]:
        if os.path.exists(p):
            sys.path.append(p)
            break
    import owlready2

def get_name(entity):
    if not entity:
        return "None"
    # owlready2 entities usually have .name
    return getattr(entity, "name", str(entity))

def load_and_print():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    ontology_path = os.path.join(script_dir, "../ontology/EWHR_integrated_new.owl")
    
    if not os.path.exists(ontology_path):
        print(f"Error: Ontology file not found at {ontology_path}")
        return

    onto = owlready2.get_ontology("file://" + ontology_path).load()
    world = owlready2.default_world
    
    # Namespaces
    ewhr = world.get_ontology("file://ewhr#")
    nep = world.get_ontology("file://nep#")
    tlo = world.get_ontology("file://tlo#")

    situations = list(ewhr.Situation.instances())
    agent_plans = list(ewhr.AgentPlan.instances())
    plan_actions = list(ewhr.PlanAction.instances())
    agent_actions = list(ewhr.AgentAction.instances())
    
    # Norms
    obligations = list(ewhr.Obligation.instances()) if hasattr(ewhr, 'Obligation') else []
    prohibitions = list(ewhr.Prohibition.instances()) if hasattr(ewhr, 'Prohibition') else []
    permissions = list(ewhr.Permission.instances()) if hasattr(ewhr, 'Permission') else []
    norms = obligations + prohibitions + permissions
    
    facts = list(ewhr.Fact.instances())

    print("══════════════════════════════════════════════════════════════")
    print("  EWHR Ontology — Decision Graph")
    print("══════════════════════════════════════════════════════════════\n")

    # 1. SITUATIONS
    print(f"SITUATIONS ({len(situations)} individuals)")
    print("──────────────────────────────────────────")
    
    # Map Situation to Plans that have it as goal
    sit_to_plans = {s: [] for s in situations}
    for p in agent_plans:
        goals = getattr(p, "has_plan_goal", [])
        for g in goals:
            if g in sit_to_plans:
                sit_to_plans[g].append(p)
                
    for s in situations:
        print(f"  ● {get_name(s)}")
        
        cond = getattr(s, "detection_condition", [])
        if cond:
            try:
                # Assuming first element is JSON string
                parsed = json.loads(cond[0])
                cond_str = ", ".join(f"{k}={v}" for k, v in parsed.items())
            except:
                cond_str = cond[0]
            print(f"    Detection: {cond_str}")
        else:
            print("    Detection: (none — ontology-only, no sensor rule)")
            
        src = getattr(s, "detection_source", [])
        if src:
            print(f"    Source:    {src[0]}")
            
        triggered = sit_to_plans.get(s, [])
        if triggered:
            print(f"    Triggers Plan: {', '.join(get_name(p) for p in triggered)}")
        print()

    # 2. AGENT PLANS
    print(f"AGENT PLANS ({len(agent_plans)} plans)")
    print("──────────────────────────────────────────")
    for p in agent_plans:
        print(f"  ■ {get_name(p)}")
        goals = getattr(p, "has_plan_goal", [])
        if goals:
            print(f"    Goal Situation: {', '.join(get_name(g) for g in goals)}")
            
        sats = getattr(p, "satisfies", [])
        if sats:
            sat_strs = []
            for sat in sats:
                state = getattr(sat, "state", [])
                st_name = get_name(state[0]) if state else "unknown"
                st_marker = "✓" if st_name == "activated" else "?"
                sat_strs.append(f"{get_name(sat)} {st_marker} {st_name}")
            print(f"    Satisfies Norm: {', '.join(sat_strs)}")
            
        actions = getattr(p, "contains", [])
        if actions:
            print("    Actions:")
            for i, a in enumerate(actions, 1):
                impls = getattr(a, "is_implemented_by", [])
                impl_name = get_name(impls[0]) if impls else "None"
                print(f"      {i}. {get_name(a)} → {impl_name}")
                if impls:
                    est = getattr(impls[0], "establishes", [])
                    if est:
                        print(f"         Establishes: {', '.join(get_name(e) for e in est)}")
        print()

    # 3. NORMS
    print(f"NORMS ({len(norms)} norms)")
    print("──────────────────────────────────────────")
    for n in norms:
        # Determine type
        if n in obligations: n_type = "Obligation"
        elif n in prohibitions: n_type = "Prohibition"
        elif n in permissions: n_type = "Permission"
        else: n_type = "Unknown"
        
        state = getattr(n, "state", [])
        st_name = get_name(state[0]) if state else "unknown"
        print(f"  ⚖ {get_name(n)} [{n_type}] — {st_name}")
    print()

    # 4. FACTS
    print(f"FACTS ({len(facts)} fact individuals)")
    print("──────────────────────────────────────────")
    for f in facts:
        print(f"  ◆ {get_name(f)}")
    print()

    # 5. TRAVERSAL CHAINS
    print("TRAVERSAL CHAINS (complete Situation → Plan → PlanAction → AgentAction → Fact)")
    print("──────────────────────────────────────────")
    for s in situations:
        triggered = sit_to_plans.get(s, [])
        if not triggered:
            continue
        print(f"  {get_name(s)}")
        for i, p in enumerate(triggered):
            sats = getattr(p, "satisfies", [])
            sat_str = ""
            if sats:
                sat_str = f" (satisfies: {', '.join(get_name(sat) for sat in sats)})"
                
            is_last_plan = (i == len(triggered) - 1)
            p_prefix = "    └─" if is_last_plan else "    ├─"
            print(f"{p_prefix} {get_name(p)}{sat_str}")
            
            actions = getattr(p, "contains", [])
            for j, a in enumerate(actions):
                is_last_action = (j == len(actions) - 1)
                a_prefix = "       └─" if is_last_action else "       ├─"
                
                impls = getattr(a, "is_implemented_by", [])
                impl_name = get_name(impls[0]) if impls else "None"
                est_name = ""
                if impls:
                    est = getattr(impls[0], "establishes", [])
                    if est:
                        est_name = " → " + ", ".join(get_name(e) for e in est)
                
                print(f"{a_prefix} {get_name(a)} → {impl_name}{est_name}")
        print()

if __name__ == "__main__":
    load_and_print()
