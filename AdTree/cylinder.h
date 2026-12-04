#ifndef ADTREE_CYLINDER_H
#define ADTREE_CYLINDER_H

/*
*	Copyright (C) 2019 by
*       Shenglan Du (dushenglan940128@163.com)
*       Liangliang Nan (liangliang.nan@gmail.com)
*       3D Geoinformation, TU Delft, https://3d.bk.tudelft.nl
*
*	This file is part of AdTree, which implements the 3D tree
*   reconstruction method described in the following paper:
*   -------------------------------------------------------------------------------------
*       Shenglan Du, Roderik Lindenbergh, Hugo Ledoux, Jantien Stoter, and Liangliang Nan.
*       AdTree: Accurate, Detailed, and Automatic Modeling of Laser-Scanned Trees.
*       Remote Sensing. 2019, 11(18), 2074.
*   -------------------------------------------------------------------------------------
*   Please consider citing the above paper if you use the code/program (or part of it).
*
*	AdTree is free software; you can redistribute it and/or modify
*	it under the terms of the GNU General Public License Version 3
*	as published by the Free Software Foundation.
*
*	AdTree is distributed in the hope that it will be useful,
*	but WITHOUT ANY WARRANTY; without even the implied warranty of
*	MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
*	GNU General Public License for more details.
*
*	You should have received a copy of the GNU General Public License
*	along with this program. If not, see <http://www.gnu.org/licenses/>.
*/

#include <cstddef>
#include <vector>

#include <3rd_party/kd_tree/Vector3D.h>
#include "optimizer_lm.h"

/**
 * A finite cylinder defined by two points on its axis and a radius.
 *
 * `LeastSquaresFit()` refines the seven cylinder parameters (two axis points
 * and the radius) so that the cylinder best fits a set of weighted points.
 * Each input point is expected to be a 4-element vector:
 *
 *     [x, y, z, weight]
 */
class Cylinder
{
public:
    Cylinder() = default;
    ~Cylinder() = default;

    // Initialize the cylinder from two axis points and a radius.
    Cylinder(const Vector3D& axisPos1, const Vector3D& axisPos2, float radius);

    // Fit the cylinder to the points in [begin, end) with least squares.
    template <class IteratorT>
    bool LeastSquaresFit(IteratorT begin, IteratorT end);

    // Accessors for the fitted parameters.
    Vector3D GetAxisPosition1() { return m_axisPos1; }
    Vector3D GetAxisPosition2() { return m_axisPos2; }
    double   GetRadius() { return m_radius; }
    void     SetAxisPosition1(Vector3D pos) { m_axisPos1 = pos; }
    void     SetAxisPosition2(Vector3D pos) { m_axisPos2 = pos; }
    void     SetRadius(double r) { m_radius = r; }

private:
    Vector3D m_axisPos1;    // first point on the cylinder axis
    Vector3D m_axisPos2;    // second point on the cylinder axis
    double   m_radius;      // cylinder radius
};

inline Cylinder::Cylinder(const Vector3D& axisPos1, const Vector3D& axisPos2, float radius)
    : m_axisPos1(axisPos1)
    , m_axisPos2(axisPos2)
    , m_radius(radius)
{
}

/**
 * Objective function used by the Levenberg-Marquardt optimizer.
 *
 * `data` is a column-major m x 4 matrix: x[i], y[i], z[i], weight[i].
 * The residual of point i is the (signed) distance to the cylinder surface
 * multiplied by the point weight.
 */
inline void evaluate_cylinder(double* data, int m, int n, double* var, double* fvec, int iflag)
{
    (void)n;      // `n` (number of parameters) is unused here
    (void)iflag;  // `iflag` (residual/Jacobian request) is unused here

    // Unpack the cylinder parameters: two axis points plus the radius.
    const Vector3D p1(var[0], var[1], var[2]);
    const Vector3D p2(var[3], var[4], var[5]);
    const double   r = var[6];

    // Length of the axis. `normalize()` mutates its receiver and returns the
    // original length as a float.
    const float axis_length = (p2 - p1).normalize();

    for (int i = 0; i < m; ++i) {
        const Vector3D p(data[i], data[i + m], data[i + m * 2]);

        // Distance from the point to the infinite axis line.
        Vector3D cross = Vector3D::crossProduct(p - p1, p - p2);
        const double d = cross.normalize() / axis_length;

        fvec[i] = (d - r) * data[i + m * 3];
    }
}

template <class IteratorT>
bool Cylinder::LeastSquaresFit(IteratorT begin, IteratorT end)
{
    const int m = static_cast<int>(end - begin); // number of points
    const int n = 7;                             // number of unknowns

    // Initial guess: the current cylinder parameters.
    double param[7];
    for (std::size_t i = 0; i < 3; ++i)
        param[i] = m_axisPos1[i];
    for (std::size_t i = 0; i < 3; ++i)
        param[i + 3] = m_axisPos2[i];
    param[6] = m_radius;

    // Copy the input points into the column-major layout expected by the
    // optimizer: x[0..m), y[0..m), z[0..m), weight[0..m).
    std::vector<double> data(static_cast<std::size_t>(4 * m));
    int index = 0;
    for (IteratorT pIter = begin; pIter != end; ++pIter) {
        const std::vector<double>& p = *pIter;
        data[index]         = p[0];
        data[index + m]     = p[1];
        data[index + 2 * m] = p[2];
        data[index + 3 * m] = p[3];
        ++index;
    }

    // Run the Levenberg-Marquardt optimization.
    Optimizer_LM lmo;
    const bool result = lmo.optimize(m, n, param,
                                     reinterpret_cast<Optimizer_LM::lm_evaluate_func*>(evaluate_cylinder),
                                     data.data());
    if (!result)
        return false;

    // Store the optimized parameters.
    for (std::size_t i = 0; i < 3; ++i)
        m_axisPos1[i] = param[i];
    for (std::size_t i = 0; i < 3; ++i)
        m_axisPos2[i] = param[i + 3];
    m_radius = param[6];

    return true;
}

#endif
