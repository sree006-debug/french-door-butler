# One order as published in /butler/status (design §5.1, §6).
# `status` is the business outcome; `food` is where the food physically is.
# Values match butler_robot.core.model (OrderStatus, FoodState, FailReason).

# status
uint8 PENDING=0
uint8 ASSIGNED=1
uint8 IN_DELIVERY=2
uint8 DELIVERED=3
uint8 CANCELLED=4
uint8 FAILED=5

# food
uint8 FOOD_NOT_LOADED=0
uint8 FOOD_ON_BOARD=1
uint8 FOOD_HANDED_OVER=2
uint8 FOOD_RETURNED_TO_KITCHEN=3
uint8 FOOD_UNLOADED_AT_HOME=4

# reason (only meaningful when status == FAILED)
uint8 REASON_NONE=0
uint8 REASON_KITCHEN_TIMEOUT=1
uint8 REASON_TABLE_TIMEOUT=2
uint8 REASON_NAV_FAILED=3

# return_policy (always resolved; never DEFAULT here)
uint8 POLICY_VIA_KITCHEN=1
uint8 POLICY_DIRECT_HOME=2

string order_id
string table
string batch_id        # empty while PENDING
uint8  status
uint8  food
uint8  reason
uint8  return_policy
