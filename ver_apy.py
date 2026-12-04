import inspect
from DobotTCP import Dobot

print([n for n in dir(Dobot) if not n.startswith("_")])
print()
for n in ["Sync", "GetPose", "DI", "ToolDI", "DO", "ToolDO", "MovL", "MovJ", "SpeedFactor"]:
    o = getattr(Dobot, n, None)
    if o is None:
        print(n, "-> NO EXISTE")
        continue
    try:
        print(n, inspect.signature(o))
    except ValueError:
        print(n, "-> sobrecargado:", [[t.__name__ for t in k] for k in getattr(o, "funcs", {})] or o.__doc__)