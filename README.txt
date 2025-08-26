Renderer.cpp 	- #define PARALLEL_EXECUTION // enable parallel execution
DataTypes.h		- #define USE_PLUCKER		 // enable my implementation of plucker line ray-triangle intersection test
main.cpp		- #define REFERENCE_SCENE
				or							 // switching between scenes
				  #define BUNNY_SCENE
				  
Camera controls are similar to that of unreal engine
Also it uses BVH acceleration structure for higher efficiency