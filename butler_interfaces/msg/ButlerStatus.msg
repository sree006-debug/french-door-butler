# Full observable state of the butler (design §5.1). Published on change only,
# QoS reliable + transient_local, depth 1.

string STATE_IDLE=IDLE
string STATE_BATCHING=BATCHING
string STATE_NAVIGATING=NAVIGATING
string STATE_WAITING=WAITING
string STATE_ERROR=ERROR

string PURPOSE_PICKUP=PICKUP
string PURPOSE_DELIVER=DELIVER
string PURPOSE_RETURN=RETURN
string PURPOSE_HOME=HOME

builtin_interfaces/Time stamp
string  robot_state                     # one of STATE_*
string  batch_id                        # empty when no batch is open
string  stop_location                   # current target or waiting location
string  stop_purpose                    # one of PURPOSE_*, empty if none
uint8   wait_type                       # Confirm.srv type expected now; 0 = not waiting
builtin_interfaces/Time wait_deadline   # zero = no deadline (or not waiting)
uint32  nav_attempt                     # 1-based attempt for the current goal; 0 = none
bool    operator_action_required        # home unload pending, or ERROR
string  message                         # human-readable summary
Order[] orders
