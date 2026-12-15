#include <GLFW/glfw3.h>

#include <fstream>
#include <iostream>

// Raw system-GLFW baseline for attributing external driver diagnostics.
// No RoMuJoCo or MuJoCo objects participate.
int main(int argc, char** argv) {
  if (argc != 2 || !glfwInit()) {
    return 1;
  }
  GLFWwindow* window = glfwCreateWindow(320, 240, "Raw GLFW baseline", nullptr, nullptr);
  if (!window) {
    glfwTerminate();
    return 1;
  }
  glfwMakeContextCurrent(window);
  glClear(GL_COLOR_BUFFER_BIT);
  const auto list = glGenLists(1);
  glNewList(list, GL_COMPILE);
  glBegin(GL_TRIANGLES);
  glVertex2f(0, 0);
  glVertex2f(.5f, 0);
  glVertex2f(0, .5f);
  glEnd();
  glEndList();
  glCallList(list);
  glDeleteLists(list, 1);
  glfwSwapBuffers(window);
  std::cout << "renderer=" << glGetString(GL_RENDERER) << '\n';
  std::ifstream maps("/proc/self/maps");
  std::ofstream saved(argv[1]);
  saved << maps.rdbuf();
  saved.close();
  glfwDestroyWindow(window);
  glfwTerminate();
}
