import sys
import os

# owlready2 import with fallback paths for ROS environments
try:
    import owlready2
except ImportError:
    home = os.path.expanduser("~")
    possible_paths = [
        os.path.join(home, ".pyenv/versions/3.11.0/envs/ros-venv/lib/python3.11/site-packages"),
        os.path.join(home, ".pyenv/versions/webots-venv/lib/python3.11/site-packages"),
    ]
    for path in possible_paths:
        if os.path.exists(path):
            sys.path.append(path)
            break
    import owlready2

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

    tbox_file = os.path.join(onto_dir, 'ERAS-EWHR-owl-manchester-axioms2.owl')
    abox_file = os.path.join(onto_dir, 'ERAS-EWHR-M0-instance-model.owl')
    integrated_file = os.path.join(onto_dir, 'EWHR_integrated_new.owl')

    # Append onto_path so owlready2 knows where to search
    if onto_dir not in owlready2.onto_path:
        owlready2.onto_path.append(onto_dir)

    print(f"[load_ontology] Attempting to load integrated ontology from {onto_dir}")

    try:
        if os.path.exists(integrated_file):
            # Load the single merged RDF/XML file
            w = get_ontology(f"file://{integrated_file}").load()
            print("[load_ontology] Successfully loaded EWHR_integrated_new.owl (RDF/XML).")
        else:
            raise FileNotFoundError(f"Missing {integrated_file}. Please run 'make ontology'.")
    except Exception as e:
        print(f"[load_ontology] Error loading ontology: {e}")
        raise e

    return default_world
