"""Генерація SDF коробки-перешкоди та команди gz для створення моделі у світі."""


def box_obstacle_sdf(name, x, y, size_x, size_y, height):
    """SDF статичної перешкоди-коробки, що стоїть на підлозі."""
    for value in (size_x, size_y, height):
        if value <= 0:
            raise ValueError("розміри перешкоди мають бути додатними")
    size = f"{size_x} {size_y} {height}"
    return (
        f"<sdf version='1.9'><model name='{name}'><static>true</static>"
        f"<pose>{x} {y} {height / 2.0} 0 0 0</pose><link name='link'>"
        f"<collision name='c'><geometry><box><size>{size}</size></box></geometry></collision>"
        f"<visual name='v'><geometry><box><size>{size}</size></box></geometry>"
        f"<material><diffuse>0.8 0.2 0.2 1</diffuse></material></visual>"
        f"</link></model></sdf>")


def gz_create_command(world_name, sdf, timeout_ms=3000):
    """Аргументи `gz service` для створення моделі (protobuf text)."""
    return [
        "gz", "service", "-s", f"/world/{world_name}/create",
        "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
        "--timeout", str(timeout_ms), "--req", f'sdf: "{sdf}"',
    ]
