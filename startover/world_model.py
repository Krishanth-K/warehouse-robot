"""Read-only views of the EWHR ontology used by the nodes.

Everything the robot needs to *know* (where things are, which norms exist, what
they mean, which situations they belong to, which derogations and dilemmas are
modelled) is read here from the loaded owlready2 world with SPARQL, so the
ontology is the single source of truth. Nothing in this module mutates the world.

Site calibration for the real robot: `config/site_overrides.yaml` may override
the coordinates of named individuals without editing the ontology.
"""

import os
from typing import Dict, List, Optional, Tuple

EWHR = "file://ewhr#"
NEP = "file://nep#"
DEONTIC_TYPES = ("Obligation", "Prohibition", "Permission")

_PREFIXES = f"PREFIX ewhr: <{EWHR}>\nPREFIX nep: <{NEP}>\n"


def _name(entity) -> Optional[str]:
    if entity is None:
        return None
    return getattr(entity, "name", str(entity))


def _rows(world, query: str) -> list:
    return list(world.sparql(_PREFIXES + query, error_on_undefined_entities=False))


# ---------------------------------------------------------------------------
# Geometry
# ---------------------------------------------------------------------------

def parse_boundary(text: str) -> List[Tuple[float, float]]:
    """Parse "x1,y1 x2,y2 ..." into a list of (x, y) tuples."""
    pts = []
    for pair in (text or "").split():
        x, y = pair.split(",")
        pts.append((float(x), float(y)))
    return pts


def point_in_polygon(x: float, y: float, poly) -> bool:
    inside = False
    n = len(poly)
    if n < 3:
        return False
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > y) != (yj > y):
            x_cross = (xj - xi) * (y - yi) / (yj - yi) + xi
            if x < x_cross:
                inside = not inside
        j = i
    return inside


def distance_to_polygon(x: float, y: float, poly) -> float:
    """Euclidean distance from a point to a polygon (0 inside)."""
    if point_in_polygon(x, y, poly):
        return 0.0
    best = float("inf")
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        dx, dy = x2 - x1, y2 - y1
        seg = dx * dx + dy * dy
        t = 0.0 if seg == 0 else max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / seg))
        px, py = x1 + t * dx, y1 + t * dy
        best = min(best, ((x - px) ** 2 + (y - py) ** 2) ** 0.5)
    return best


def _load_overrides() -> dict:
    try:
        import yaml
    except ImportError:
        return {}
    candidates = [os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "site_overrides.yaml")]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(os.path.join(get_package_share_directory("startover"), "config", "site_overrides.yaml"))
    except Exception:
        pass
    for path in candidates:
        if os.path.exists(path):
            with open(path) as f:
                data = yaml.safe_load(f) or {}
            return data.get("overrides", {}) or {}
    return {}


def load_world_model(world, overrides: Optional[dict] = None) -> dict:
    """Return {'places': {name: {x, y, radius}}, 'areas': {name: {...}}, 'task': {...}}."""
    places: Dict[str, dict] = {}
    for ind, x, y in _rows(world, "SELECT ?i ?x ?y WHERE { ?i ewhr:x_m ?x . ?i ewhr:y_m ?y . }"):
        places[_name(ind)] = {"x": float(x), "y": float(y), "radius": 0.8}
    radii = {_name(ind): float(r) for ind, r in _rows(world, "SELECT ?i ?r WHERE { ?i ewhr:proximity_radius_m ?r . }")}
    for name, r in radii.items():
        if name in places:
            places[name]["radius"] = r

    areas: Dict[str, dict] = {}
    for ind, text in _rows(world, "SELECT ?a ?b WHERE { ?a ewhr:boundary ?b . }"):
        name = _name(ind)
        areas[name] = {
            "boundary": parse_boundary(str(text)),
            "radius": radii.get(name, 0.0),
            "area_type": None,
        }
    for ind, at in _rows(world, "SELECT ?a ?t WHERE { ?a ewhr:area_type ?t . }"):
        if _name(ind) in areas:
            areas[_name(ind)]["area_type"] = _name(at)

    task = {}
    rows = _rows(world, """
        SELECT ?t ?start ?pick ?drop WHERE {
            ?t a nep:TaskAssignment .
            OPTIONAL { ?t ewhr:starts_from ?start . }
            OPTIONAL { ?t ewhr:pickup_from ?pick . }
            OPTIONAL { ?t ewhr:deliver_to ?drop . }
        }""")
    if rows:
        t, start, pick, drop = rows[0]
        task = {"name": _name(t), "start": _name(start), "pickup": _name(pick), "deliver": _name(drop)}

    overrides = _load_overrides() if overrides is None else overrides
    for name, ov in (overrides or {}).items():
        if not isinstance(ov, dict):
            continue
        if "boundary" in ov:
            areas.setdefault(name, {"radius": 0.0, "area_type": None})["boundary"] = parse_boundary(ov["boundary"])
        point = {k: float(ov[k]) for k in ("x", "y", "radius") if k in ov}
        if point:
            places.setdefault(name, {"x": 0.0, "y": 0.0, "radius": 0.8}).update(point)
            if name in areas and "radius" in point:
                areas[name]["radius"] = point["radius"]

    return {"places": places, "areas": areas, "task": task}


# ---------------------------------------------------------------------------
# Norms
# ---------------------------------------------------------------------------

def get_norm_specs(world) -> Dict[str, dict]:
    """Everything the lifecycle and enforcement need to know about each norm."""
    specs: Dict[str, dict] = {}

    def spec(n):
        return specs.setdefault(_name(n), {
            "deontic": None, "involved": set(), "fulfilled_by": set(),
            "speed_cap": None, "restricts_area": None,
            "principles": [], "theories": [], "conflicts_with": set(),
        })

    for n, _ in _rows(world, "SELECT ?n ?s WHERE { ?n nep:state ?s . }"):
        spec(n)
    for n, s in _rows(world, "SELECT ?n ?s WHERE { ?n nep:is_involved_in ?s . }"):
        spec(n)["involved"].add(_name(s))
    for n, f in _rows(world, "SELECT ?n ?f WHERE { ?n ewhr:fulfilled_by ?f . }"):
        spec(n)["fulfilled_by"].add(_name(f))
    for n, v in _rows(world, "SELECT ?n ?v WHERE { ?n ewhr:speed_cap_mps ?v . }"):
        spec(n)["speed_cap"] = float(v)
    for n, a in _rows(world, "SELECT ?n ?a WHERE { ?n ewhr:restricts_area ?a . }"):
        spec(n)["restricts_area"] = _name(a)
    for n, p in _rows(world, "SELECT ?n ?p WHERE { ?n nep:accommodates ?p . }"):
        spec(n)["principles"].append(_name(p))
    for n, t in _rows(world, "SELECT ?n ?t WHERE { ?n nep:is_prescribed_by ?t . }"):
        spec(n)["theories"].append(_name(t))
    for a, b in _rows(world, "SELECT ?a ?b WHERE { ?a nep:conflicts_with ?b . }"):
        spec(a)["conflicts_with"].add(_name(b))
        spec(b)["conflicts_with"].add(_name(a))
    for name, s in specs.items():
        ind = world.search_one(iri=f"{EWHR}{name}")
        if ind is not None:
            types = {getattr(c, "name", "") for c in ind.is_a}
            s["deontic"] = next((t for t in DEONTIC_TYPES if t in types), None)
    return specs


def robot_plan_repertoire(world, robot_name: str = "PR2_001") -> set:
    """Plans the robot may use: `robot nep:selects_plans_from ?r . ?r nep:includes ?p` (NEP top-down route)."""
    rows = _rows(world, f"""
        SELECT ?p WHERE {{
            ewhr:{robot_name} nep:selects_plans_from ?r .
            ?r nep:includes ?p .
        }}""")
    return {_name(p) for (p,) in rows}


def nominal_speed(world, robot_name: str = "PR2_001", default: float = 0.22) -> float:
    rows = _rows(world, f"SELECT ?v WHERE {{ ewhr:{robot_name} ewhr:nominal_speed_mps ?v . }}")
    return float(rows[0][0]) if rows else default


# ---------------------------------------------------------------------------
# Derogations and roles
# ---------------------------------------------------------------------------

def get_derogation_specs(world) -> Dict[str, dict]:
    """{derogation: {suspends: [norm], max_duration: float|None, authorized_agents: {agent: role}}}."""
    specs: Dict[str, dict] = {}
    for d, n in _rows(world, "SELECT ?d ?n WHERE { ?d a nep:Derogation . ?d nep:temporarily_suspends ?n . }"):
        specs.setdefault(_name(d), {"suspends": [], "max_duration": None, "authorized_agents": {}})["suspends"].append(_name(n))
    for d, v in _rows(world, "SELECT ?d ?v WHERE { ?d ewhr:max_duration_sec ?v . }"):
        if _name(d) in specs:
            specs[_name(d)]["max_duration"] = float(v)
    for role, d, agent in _rows(world, """
            SELECT ?r ?d ?a WHERE {
                ?r ewhr:authorizes ?d .
                ?r nep:assigned_to ?a .
            }"""):
        if _name(d) in specs:
            specs[_name(d)]["authorized_agents"][_name(agent)] = _name(role)
    return specs


def get_action_derogation_links(world, action_name: str) -> Tuple[List[str], List[str]]:
    """(derogations the action nep:activates, derogations it nep:deactivates)."""
    act = f"ewhr:{action_name}"
    try:
        activates = [_name(d) for (d,) in _rows(world, f"SELECT ?d WHERE {{ {act} nep:activates ?d . }}")]
        deactivates = [_name(d) for (d,) in _rows(world, f"SELECT ?d WHERE {{ {act} nep:deactivates ?d . }}")]
    except Exception:
        return [], []
    return activates, deactivates


# ---------------------------------------------------------------------------
# Ethical dilemmas
# ---------------------------------------------------------------------------

def get_dilemma_specs(world) -> Dict[str, dict]:
    """{dilemma: {caused_by, principle, preferred, resolved_by, successor, timeout_sec}}.

    The mitigation principle is joined to *its* dilemma through
    ewhr:resolves_dilemma (the old implementation applied any principle to every
    dilemma).
    """
    specs: Dict[str, dict] = {}
    for d, n in _rows(world, "SELECT ?d ?n WHERE { ?d a nep:EthicalDilemma . ?d nep:caused_by ?n . }"):
        specs.setdefault(_name(d), {
            "caused_by": set(), "principle": None, "preferred": [],
            "resolved_by": set(), "successor": None, "timeout_sec": None,
        })["caused_by"].add(_name(n))
    for p, d, n in _rows(world, """
            SELECT ?p ?d ?n WHERE {
                ?p a nep:DilemmaMitigationPrinciple .
                ?p ewhr:resolves_dilemma ?d .
                ?p nep:ranks_preferred_norm ?n .
            }"""):
        if _name(d) in specs:
            specs[_name(d)]["principle"] = _name(p)
            specs[_name(d)]["preferred"].append(_name(n))
    for d, g in _rows(world, "SELECT ?d ?g WHERE { ?d a nep:EthicalDilemma . ?d ewhr:resolved_by ?g . }"):
        specs[_name(d)]["resolved_by"].add(_name(g))
    for d, s in _rows(world, "SELECT ?d ?s WHERE { ?d a nep:EthicalDilemma . ?d nep:succeeds ?s . }"):
        specs[_name(d)]["successor"] = _name(s)
    for d, t in _rows(world, "SELECT ?d ?t WHERE { ?d a nep:EthicalDilemma . ?d ewhr:timeout_sec ?t . }"):
        specs[_name(d)]["timeout_sec"] = float(t)
    return specs
