# these types should make it harder to e.g. mix up cell positions and world positions
type Point2dMap = tuple[float, float] # x, y (m)
type Point2dPolar = tuple[float, float] # r, theta (m, rad)
type CellPos = tuple[int, int] # x, y (cell)
type Posture = tuple[float, float, float] # x, y, theta (m, m, rad)
type CmdVel = tuple[float, float] # linear velocity m/s, angular velocity rad/s