# Aero Sim

Aerodynamic simulation, written in C++17 with OpenGL 3.3 core. Based on my [3d Render Engine](https://github.com/Divisible0/3d_render_engine), for loading and rendering the models.



## Dependencies

- A C++17 compiler
- CMake 3.10 or newer
- OpenGL 3.3 or newer
- [GLFW](https://www.glfw.org/) (window and input)
- [GLEW](https://glew.sourceforge.net/) (OpenGL function loading)
- [GLM](https://github.com/g-truc/glm) (vector and matrix math)

The simulation starts with the default `.aero_sim` configuration, defined in `src/main.cpp` on line 10:

```cpp
std::string file = argc > 1 ? argv[1] : ROOT_DIR "simulations/f16.aero_sim";
```

Shaders are loaded from the source folder, so on moving the project they need reconfiguring. 
Drag to orbit, Shift + drag or right drag to pan and scroll to zoom.



## Simulation files

An `.aero_sim` file describes one simulation: the model, the air and the particles. [sls.aero_sim](simulations/sls.aero_sim) contains every setting.

More specific documentation on simulation files can be found in [simulation.md](simulation.md).

> [!IMPORTANT]
> Models have to be `.obj` files made of triangles, with normals. In Blender, turn on **Triangulated Mesh** and **Normals** when exporting, with **-Z** as forward and **Y** as up axis. The colors come from the `.mtl` file, which has to be in the same folder. File and material names in it can't contain spaces.


## Project structure

`src/engine/` physics, trails, drawing, camera, shaders and the file readers \
`simulations/` one `.aero_sim` file per simulation \
`shaders/` GLSL vertex and fragment shaders \
`assets/` models and images \



> [!NOTE]
> [Claude](https://claude.com) was used to aid with parts of this project.

## License

Licensed under the [Apache License 2.0](LICENSE). You can use, modify and share the code, also commercially. If you redistribute it, keep the license and the [NOTICE](NOTICE) file and mark the files you changed.
