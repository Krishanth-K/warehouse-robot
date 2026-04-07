from owlready2 import *
import os

def create_ontology():
    # Define the ontology IRI
    onto_path = os.path.dirname(os.path.abspath(__file__))
    onto_file = os.path.join(onto_path, "warehouse.owl")
    onto = get_ontology("http://test.org/warehouse.owl")

    with onto:
        # Define Classes
        class Robot(Thing):
            pass

        class Location(Thing):
            pass

        class Zone(Location):
            pass

        class Task(Thing):
            pass

        # Define Object Properties
        class is_at(ObjectProperty):
            domain = [Robot]
            range = [Location]

        class assigned_to(ObjectProperty):
            domain = [Task]
            range = [Robot]

        # Define Data Properties
        class has_status(DataProperty):
            domain = [Robot, Task]
            range = [str]

        # Define Individuals
        my_robot = Robot("my_robot")
        my_robot.has_status = ["IDLE"]

        loading_dock = Zone("loading_dock")
        shelf_1 = Zone("shelf_1")
        shelf_2 = Zone("shelf_2")

        # Initial state
        my_robot.is_at = [loading_dock]

    # Save the ontology
    onto.save(file=onto_file, format="rdfxml")
    print(f"Ontology saved to {onto_file}")

if __name__ == "__main__":
    create_ontology()
