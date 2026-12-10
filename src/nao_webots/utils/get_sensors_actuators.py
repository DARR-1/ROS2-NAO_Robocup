from controller import Robot, Node

robot = Robot()

# Tabla {número: nombre} con las constantes de Node (ROTATIONAL_MOTOR, CAMERA, ...)
TIPOS = {getattr(Node, n): n for n in dir(Node)
         if n.isupper() and isinstance(getattr(Node, n), int)}

print(f'Dispositivos totales: {robot.getNumberOfDevices()}')
print(f'Paso básico de simulación: {robot.getBasicTimeStep()} ms\n')

for i in range(robot.getNumberOfDevices()):
    dev = robot.getDeviceByIndex(i)
    tipo = TIPOS.get(dev.getNodeType(), dev.getNodeType())
    print(f'{i:3d}  {dev.getName():28s} {tipo}')