# One transportation task: move a load from a pickup station to a drop-off station.

# Task states (the task state machine)
string QUEUED = "QUEUED"          # waiting for a robot
string ASSIGNED = "ASSIGNED"      # robot chosen, not moving yet
string TO_PICKUP = "TO_PICKUP"    # driving to the pickup station
string LOADING = "LOADING"        # at pickup, load being transferred
string TO_DROP = "TO_DROP"        # driving to the drop-off station
string UNLOADING = "UNLOADING"    # at drop-off
string DONE = "DONE"
string FAILED = "FAILED"
string CANCELLED = "CANCELLED"

string id                         # e.g. "T0007"
string pickup                     # zone-graph node, e.g. "PK2"
string dropoff                    # zone-graph node, e.g. "DP1"
uint8 priority                    # 0 = normal, higher = more urgent
string state
string robot                      # assigned robot ("" if none)
float32 eta_s                     # estimated time to completion (s)
uint8 attempts                    # navigation attempts used (for failure handling)
string[] route                    # current zone-graph route (node ids)
builtin_interfaces/Time created
string info                       # last event, human readable
