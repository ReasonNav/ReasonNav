# Isaacsim Environment
The scene environment 3D assets are collected from isaacsim buildin example and other online dataset. It was enhanced by adding door numbers and signs. 

## Structure
```tree
.
├── COLCON_IGNORE   # Not-a-ros2-package indicator
├── ext             # Isaacsim extension folder for scene setup
├── hospital        # Hospital scene assets, including usd,  texture and manually labeled floor plan
├── mm_robot        # mm_robot usd file. Imported from urdf, cleaned mesh, enabled ROS2 control 
├── readme.md
├── signs           # Auto-generation for general door sign (blender and python script) 
├── start_isaacsim_docker.sh    # docker entry, remember to change isaacsim/asset path 
└── start_isaacsim_host.sh      # host entry, remember to change isaacsim/asset path 
```

## Scene
### Enhancement Pipeline
The detailed pipeline of enhancement is as follow:
1. Download the 3D assets
2. Use occupation map plugin in isaacsim to generate [floor plan](hospital/signs/hospital_floor_plan.png)
3. Manually design how door numbers and signs distributed around the scene: [semantic](hospital/signs/hospital_floor_plan_semantic.png) and [area](hospital/signs/hospital_floor_plan_area.png)
4. Use Blender to automatically generate door number signs, export to fbx: [tamplate](signs/blender_src/door_number.blend) and [scripts](signs/scripts/door_signs.py)
5. Use GIMP to draw UVs for signs, export to png
6. Use Blender to generate signs from UVs, export to fbx
7. Import door number and signs into isaacsim scene, manually move to designed place: [final scene USD](hospital/hospital_env.usd)

## Robot
[mm_robot](mm_robot/mm_robot.usd) in IsaacSim. Imported from urdf, see action graph in USD for ROS API details.

## Extension
To make setup easier, an isaacsim extension is used to manager the live-cycle of the scene from load to running. 

## People in the scene
you may need manually enable `isaacsim.replicator.agent.core` and `isaacsim.replicator.agent.ui` from `windows->extension->search:agent sdg`. Check `autoload` is recommanded. 