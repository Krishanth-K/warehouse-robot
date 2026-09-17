#!/usr/bin/env python3
import sys, os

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

try:
    import graphviz
except ImportError:
    print("Error: graphviz Python package is not installed.")
    print("Please install it with:")
    print("  pip install graphviz")
    print("  sudo apt install graphviz")
    sys.exit(1)

script_dir = os.path.dirname(os.path.abspath(__file__))
ontology_path = os.path.join(script_dir, '../ontology/EWHR_integrated_new.owl')
output_path = os.path.join(script_dir, '../ontology/ewhr_decision_graph')

if not os.path.exists(ontology_path):
    print(f"Error: Ontology file not found at {ontology_path}")
    sys.exit(1)

onto = owlready2.get_ontology("file://" + ontology_path).load()
world = owlready2.default_world

dot = graphviz.Digraph(comment='EWHR Decision Graph', format='svg')
dot.attr(rankdir='TB')

added_nodes = set()

def get_name(ind):
    if hasattr(ind, 'name'):
        return ind.name
    return str(ind)

def add_node(graph, ind, shape, style, fillcolor, label=None):
    name = get_name(ind)
    if name not in added_nodes:
        if not label:
            label = name
        graph.node(name, label=label, shape=shape, style=style, fillcolor=fillcolor)
        added_nodes.add(name)

plans = []
for ind in onto.individuals():
    types = [t.name for t in ind.INDIRECT_is_a if hasattr(t, 'name')]
    if 'AgentPlan' in types:
        plans.append(ind)

for plan in plans:
    plan_name = get_name(plan)
    
    situations = getattr(plan, "has_plan_goal", [])
    if not isinstance(situations, list):
        situations = [situations]
        
    for sit in situations:
        if sit:
            sit_name = get_name(sit)
            det_cond = getattr(sit, "detection_condition", [])
            has_det = len(det_cond) > 0 if isinstance(det_cond, list) else bool(det_cond)
            fillcolor = '#d4edda' if has_det else '#e2e3e5'
            label = sit_name
            if has_det:
                label += "\n(Sensor-detected)"
            
            add_node(dot, sit, 'oval', 'filled', fillcolor, label)
            dot.edge(sit_name, plan_name, label='triggers')

    norms = getattr(plan, "satisfies", [])
    if not isinstance(norms, list):
        norms = [norms]
    for norm in norms:
        if norm:
            norm_name = get_name(norm)
            norm_types = [t.name for t in norm.INDIRECT_is_a if hasattr(t, 'name') and t.name in ['Obligation', 'Prohibition', 'Permission']]
            type_str = norm_types[0] if norm_types else "Norm"
            label = f"{norm_name}\n<<{type_str}>>"
            add_node(dot, norm, 'diamond', 'filled', '#ffeeba', label)
            dot.edge(plan_name, norm_name, label='satisfies')
            
    with dot.subgraph(name=f'cluster_{plan_name}') as c:
        c.attr(label=f"Plan: {plan_name}", style='dashed', color='blue')
        
        # Add Plan Node inside cluster (but it might have been added outside? No, graphviz allows redeclaring nodes in subgraphs if not already rendered, 
        # or we just add it to the subgraph directly. To be safe, we will add it to `c`)
        name = get_name(plan)
        if name not in added_nodes:
            c.node(name, label=name, shape='box', style='filled', fillcolor='#cce5ff')
            added_nodes.add(name)
        
        plan_actions = getattr(plan, "contains", [])
        if not isinstance(plan_actions, list):
            plan_actions = [plan_actions]
            
        for pa in plan_actions:
            if pa:
                pa_name = get_name(pa)
                if pa_name not in added_nodes:
                    c.node(pa_name, label=pa_name, shape='box', style='filled,rounded', fillcolor='#fff3cd')
                    added_nodes.add(pa_name)
                c.edge(plan_name, pa_name, label='contains')
                
                agent_actions = getattr(pa, "is_implemented_by", [])
                if not isinstance(agent_actions, list):
                    agent_actions = [agent_actions]
                for aa in agent_actions:
                    if aa:
                        aa_name = get_name(aa)
                        if aa_name not in added_nodes:
                            c.node(aa_name, label=aa_name, shape='box', style='filled', fillcolor='#e2d5f1')
                            added_nodes.add(aa_name)
                        c.edge(pa_name, aa_name, label='implemented_by')
                        
                        facts = getattr(aa, "establishes", [])
                        if not isinstance(facts, list):
                            facts = [facts]
                        for fact in facts:
                            if fact:
                                fact_name = get_name(fact)
                                add_node(dot, fact, 'hexagon', 'filled', '#c3e6cb', fact_name)
                                dot.edge(aa_name, fact_name, label='establishes')

try:
    dot.render(output_path, cleanup=True)
    print(f"Graph generated at {output_path}.svg")
except Exception as e:
    print(f"Error rendering graph: {e}")
    sys.exit(1)
