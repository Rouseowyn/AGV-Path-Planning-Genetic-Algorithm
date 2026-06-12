grid_map = [
[0,0,0,0,0,0],
[0,1,0,1,0,1],
[0,0,0,0,0,0],
[0,1,0,1,0,1],
[0,0,0,0,0,0],
[0,1,0,1,0,1],
[0,1,0,1,0,1],
[0,0,0,0,0,0],
[0,1,0,1,0,1],
[0,0,0,0,0,0]
]

grid_size = 0.5
height = 0.5

world_file = "grid_world.world"

world_header = """<?xml version="1.0" ?>
<sdf version="1.6">
<world name="agv_grid_world">

<include>
  <uri>model://ground_plane</uri>
</include>

<include>
  <uri>model://sun</uri>
</include>
"""

world_footer = """
</world>
</sdf>
"""

def create_obstacle(name, x, y):

    return f"""
<model name="{name}">
  <static>true</static>
  <pose>{x} {y} {height/2} 0 0 0</pose>

  <link name="link">

    <collision name="collision">
      <geometry>
        <box>
          <size>{grid_size} {grid_size} {height}</size>
        </box>
      </geometry>
    </collision>

    <visual name="visual">
      <geometry>
        <box>
          <size>{grid_size} {grid_size} {height}</size>
        </box>
      </geometry>
    </visual>

  </link>

</model>
"""

with open(world_file, "w") as f:

    f.write(world_header)

    obs_id = 0

    for row in range(len(grid_map)):
        for col in range(len(grid_map[row])):

            if grid_map[row][col] == 1:

                x = col * grid_size + grid_size/2
                y = row * grid_size + grid_size/2

                obs_id += 1
                f.write(create_obstacle(f"obs_{obs_id}", x, y))

    f.write(world_footer)

print("World file generated:", world_file)