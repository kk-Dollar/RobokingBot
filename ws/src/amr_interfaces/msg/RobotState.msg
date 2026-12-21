# What the FMS knows about one robot.
string IDLE = "IDLE"
string BUSY = "BUSY"              # executing a task
string WAITING = "WAITING"        # waiting for a zone reservation (traffic)
string RECOVERING = "RECOVERING"  # handling a navigation failure / deadlock
string OFFLINE = "OFFLINE"

string name                       # namespace, e.g. "robot1"
string state
string task_id                    # "" if idle
geometry_msgs/Pose2D pose         # in the map frame
string current_node               # nearest zone-graph node
string[] reserved_zones           # zones this robot currently holds
