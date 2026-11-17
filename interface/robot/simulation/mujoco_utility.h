#ifndef _MUJOCO_UTILITY_H_
#define _MUJOCO_UTILITY_H_

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <thread>

#ifndef mjUSESINGLE
using mjtVec3 = Eigen::Vector3d;
using mjtMat3 = Eigen::Matrix3d;
using mjtQuat = Eigen::Quaterniond;
using mjtAngleAxis = Eigen::AngleAxisd;
#else
typedef Eigen::Vector3f mjtVec3;
typedef Eigen::Matrix3f mjtMat3;
typedef Eigen::Quaternionf mjtQuat;
typedef Eigen::AngleAxisf mjtAngleAxis;
#endif

/*--------绘制直线--------*/
inline void DrawLine(mjvScene *scn, mjtNum *from, mjtNum *to, mjtNum width, float *rgba) {
  scn->ngeom += 1;
  mjvGeom *geom = scn->geoms + scn->ngeom - 1;
  mjv_initGeom(geom, mjGEOM_SPHERE, NULL, NULL, NULL, rgba);
  mjv_connector(geom, mjGEOM_LINE, width, from, to);
}

/*--------绘制箭头--------*/
inline void DrawArrow(mjvScene *scn, mjtNum *from, mjtNum *to, mjtNum width, float rgba[4]) {
  scn->ngeom += 1;
  mjvGeom *geom = scn->geoms + scn->ngeom - 1;
  mjv_initGeom(geom, mjGEOM_SPHERE, NULL, NULL, NULL, rgba);
  mjv_connector(geom, mjGEOM_ARROW, width, from, to);
}

/*--------绘制几何体--------*/
inline void DrawGeometry(mjvScene *scn, int type, mjtNum *size, mjtNum *pos, mjtNum *mat, float rgba[4]) {
  scn->ngeom += 1;
  mjvGeom *geom = scn->geoms + scn->ngeom - 1;
  mjv_initGeom(geom, type, size, pos, mat, rgba);
}

/*--------绘制坐标系--------*/
inline void DrawCoordinate(mjvScene *scn, mjtNum *pos, mjtNum *quat, float transparency = 1.) {
  float red[4] = {1, 0, 0, transparency}, green[4] = {0, 1, 0, transparency}, blue[4] = {0, 0, 1, transparency};
  mjtNum width = 0.005, length = 0.25;
  mjtNum x1[3], y1[3], z1[3];
  mjtQuat Q(quat[0], quat[1], quat[2], quat[3]);
  mjtMat3 R = Q.matrix();
  for (int i = 0; i < 3; i++) {
    x1[i] = length * R(i, 0) + pos[i];
    y1[i] = length * R(i, 1) + pos[i];
    z1[i] = length * R(i, 2) + pos[i];
  }
  DrawArrow(scn, pos, x1, width, red);
  DrawArrow(scn, pos, y1, width, green);
  DrawArrow(scn, pos, z1, width, blue);
}

#endif  // _MUJOCO_UTILITY_H_