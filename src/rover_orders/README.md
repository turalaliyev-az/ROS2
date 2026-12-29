# rover_orders

Delivery orders: the robot fetches goods at one saved place, takes them to
another, hands them over against a four-digit code and goes home.

`orders_node` only decides where to go next. The web panel (`rover_web`) starts
it, drives each trip as an ordinary goal (same checks, same STOP) and reports
how it ended. Topics: `orders/command`, `orders/state`, `orders/event`, JSON,
described at the top of [orders_node.cpp](src/orders_node.cpp).

| Stage | The robot | Goes on when |
|---|---|---|
| to_pickup | drives to the pickup | it arrives |
| loading | waits, 10 min | "Yük qoyuldu" is pressed (else the order is off) |
| to_dropoff | drives to the recipient | it arrives |
| handover | waits, 10 min | the code is right (else the goods go back) |
| taking | waits, 5 min | "Götürdüm" is pressed (else the orders pause) |
| returning, unloading | brings the goods back, waits | they are taken off |

- It leaves 5 s after a button press.
- A place with no way to it is tried three times; then the order fails, or the
  goods go back.
- STOP, the joystick, another goal, a dead sensor or a restart pause the
  orders. Only "Sifarişlərə davam et" makes the robot go on.
- Five wrong codes lock the code for a minute. The robot's own screen takes the
  code but never shows it.
- Orders are kept in `~/.rover/orders.json`, written so that a power cut leaves
  the old or the new file, and with a copy.
- The robot cannot feel its load, and the box has no lock: "loaded" and "taken"
  are what people press.
