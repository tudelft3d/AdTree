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

#include "skeleton.h"
#include "cylinder.h"

#include <easy3d/core/point_cloud.h>
#include <easy3d/core/surface_mesh.h>
#include <easy3d/core/random.h>
#include <easy3d/core/principal_axes.h>
#include <3rd_party/tetgen/tetgen.h>

#include <algorithm>
#include <cassert>
#include <cfloat>
#include <cmath>
#include <iostream>
#include <map>
#include <set>

using namespace boost;
using namespace easy3d;

Skeleton::Skeleton()
    : cloud_points_(nullptr)
    , kd_tree_(nullptr)
    , root_vertex_()
    , root_position_()
    , trunk_radius_(0.0)
    , tree_height_(0.0)
    , bounding_distance_(0.0)
    , quiet_(true)
{
}

Skeleton::~Skeleton()
{
    delete kd_tree_;
    delete[] cloud_points_;
}


bool Skeleton::build_delaunay(const PointCloud* cloud)
{
    // Start from an empty graph.
    delaunay_.clear();

    // Add one graph vertex per input point. Note that `centralize_main_points()`
    // returns the (possibly shifted) positions used by the skeleton, while the
    // tetrahedralization below still uses the original point positions.
    if (!quiet_)
        std::cout << "read vertices into the delaunay..." << std::endl;
    const int num_points = cloud->n_vertices();
    PointCloud::VertexProperty<vec3> points = cloud->get_vertex_property<vec3>("v:point");
    std::vector<Vector3D> new_vertices = centralize_main_points(const_cast<PointCloud*>(cloud));
    for (int i = 0; i < num_points; ++i) {
        SGraphVertexProp vertex_prop;
        vertex_prop.cVert = vec3(new_vertices[i].x, new_vertices[i].y, new_vertices[i].z);
        vertex_prop.nParent = 0;
        vertex_prop.lengthOfSubtree = 0.0;
        add_vertex(vertex_prop, delaunay_);
    }

    // Build the Delaunay tetrahedralization with tetgen.
    if (!quiet_)
        std::cout << "generate delaunay edges..." << std::endl;
    tetgenio tet_in, tet_out;
    tet_in.numberofpoints = num_points;
    tet_in.pointlist = new REAL[tet_in.numberofpoints * 3];
    int count = 0;
    for (auto v : cloud->vertices()) {
        tet_in.pointlist[count * 3 + 0] = points[v].x;
        tet_in.pointlist[count * 3 + 1] = points[v].y;
        tet_in.pointlist[count * 3 + 2] = points[v].z;
        ++count;
    }

    // "Q" = quiet: suppress tetgen's output. The buffer must be writable
    // because tetgen may modify the switches string.
    char tet_switches[] = "Q";
    tetrahedralize(tet_switches, &tet_in, &tet_out);

    // Each tetrahedron contributes six edges (all vertex pairs). Adding an
    // edge twice is harmless because the graph uses `boost::setS` for edges.
    for (long tet_index = 0; tet_index < tet_out.numberoftetrahedra; ++tet_index) {
        const long first = tet_index * tet_out.numberofcorners;
        for (long i = first; i < first + tet_out.numberofcorners; ++i) {
            for (long j = i + 1; j < first + tet_out.numberofcorners; ++j) {
                add_edge(vertex(tet_out.tetrahedronlist[i], delaunay_),
                         vertex(tet_out.tetrahedronlist[j], delaunay_), delaunay_);
            }
        }
    }

    // The Delaunay edge weight is simply its geometric length.
    if (!quiet_)
        std::cout << "compute Delaunay graph edges weights..." << std::endl;
    compute_delaunay_weight();

    if (!quiet_)
        std::cout << "finish the delaunay graph building!" << std::endl;
    return true;
}


bool Skeleton::extract_mst()
{
    // Start from an empty graph.
    mst_.clear();

    // Create the MST vertices. The graph is `vecS`, so vertex i in `mst_`
    // corresponds to vertex i in `delaunay_`.
    if (!quiet_)
        std::cout << "extracting MST..." << std::endl;
    std::pair<SGraphVertexIterator, SGraphVertexIterator> vp = vertices(delaunay_);
    for (SGraphVertexIterator iter = vp.first; iter != vp.second; ++iter) {
        SGraphVertexProp vertex_prop;
        vertex_prop.cVert = delaunay_[*iter].cVert;
        vertex_prop.nParent = 0;
        vertex_prop.lengthOfSubtree = 0.0;
        add_vertex(vertex_prop, mst_);
    }

    // The root is the lowest vertex of the tree.
    if (!quiet_)
        std::cout << "get the root vertex..." << std::endl;
    compute_root_vertex(&mst_);

    // Run Dijkstra from the root on the Delaunay graph. The resulting
    // predecessor map defines the minimum spanning tree.
    if (!quiet_)
        std::cout << "compute the shortest spanning tree..." << std::endl;
    std::vector<double> distances(num_vertices(delaunay_));
    std::vector<SGraphVertexDescriptor> predecessors(num_vertices(delaunay_));
    dijkstra_shortest_paths(delaunay_, root_vertex_,
                            weight_map(get(&SGraphEdgeProp::nWeight, delaunay_))
                                .distance_map(&distances[0])
                                .predecessor_map(&predecessors[0]));

    // Copy the shortest-path tree into `mst_`. The root is its own parent.
    for (unsigned int i = 0; i < predecessors.size(); ++i) {
        if (vertex(i, mst_) != predecessors.at(i)) {
            SGraphEdgeProp edge_prop;
            edge_prop.nWeight = 0.0;
            edge_prop.nRadius = 0.0;
            edge_prop.vecPoints.clear();
            add_edge(vertex(i, mst_), vertex(predecessors.at(i), mst_), edge_prop, mst_);
        }
        mst_[vertex(i, mst_)].nParent = predecessors.at(i);
    }

    // Accumulate the subtree lengths; the edge weights are later derived
    // from these lengths.
    if (!quiet_)
        std::cout << "compute the subtree length for each vertex..." << std::endl;
    compute_length_of_subtree(&mst_, root_vertex_);
    if (!quiet_)
        std::cout << "finish the minimum spanning tree extraction!" << std::endl;

    return true;
}


bool Skeleton::simplify_skeleton()
{
    // Step 1: drop short branches whose subtree is negligible.
    if (!quiet_)
        std::cout << "step 1: eliminate unimportant small edges" << std::endl;
    // A child is kept only if at least 1.9% of the parent's subtree length
    // lies below it. The value is part of the published method's tuning.
    keep_main_skeleton(&mst_, 0.019);

    // Step 2: remove redundant vertices created by the simplification.
    if (!quiet_)
        std::cout << "step 2: iteratively merge collapsed edges" << std::endl;
    merge_collapsed_edges();

    if (!quiet_)
        std::cout << "finish the skeleton graph refining!" << std::endl;
    return true;
}


// Approximate each skeleton path by a Hermite curve with varying radius.
bool Skeleton::smooth_skeleton()
{
    if (num_edges(simplified_skeleton_) < 2) {
        std::cout << "skeleton does not exist!" << std::endl;
        return false;
    }

    smoothed_skeleton_.clear();
    if (!quiet_)
        std::cout << "smoothing skeleton..." << std::endl;

    // Split the skeleton into paths from the root (or a branch point) to a
    // leaf. Each path is smoothed independently.
    std::vector<Path> path_list;
    get_graph_for_smooth(path_list);

    // Number of curve samples per unit length.
    const int slices_per_unit = 20;

    for (std::size_t path_index = 0; path_index < path_list.size(); ++path_index) {
        const Path& current_path = path_list[path_index];
        std::vector<vec3>   interpolated_points;
        std::vector<double> interpolated_radii;

        // Number of samples for each segment of the current path.
        std::vector<int> segment_slices;

        for (std::size_t node = 0; node + 1 < current_path.size(); ++node) {
            const SGraphVertexDescriptor source_v = current_path[node];
            const SGraphVertexDescriptor target_v = current_path[node + 1];
            const vec3 source_pos = simplified_skeleton_[source_v].cVert;
            const vec3 target_pos = simplified_skeleton_[target_v].cVert;
            const float branch_length = easy3d::distance(source_pos, target_pos);
            segment_slices.push_back(std::max(static_cast<int>(branch_length * slices_per_unit), 2));

            // Compute the tangents at both ends of the segment. At the root
            // (and at leaves) the tangent is simply the segment direction.
            vec3 source_tangent;
            vec3 target_tangent;

            if (source_v == simplified_skeleton_[source_v].nParent) {
                // The source is the root vertex.
                source_tangent = (target_pos - source_pos).normalize();
            }
            else {
                const SGraphVertexDescriptor source_parent = simplified_skeleton_[source_v].nParent;
                source_tangent = (target_pos - simplified_skeleton_[source_parent].cVert).normalize();
            }

            if ((out_degree(target_v, simplified_skeleton_) == 1) &&
                (target_v != simplified_skeleton_[target_v].nParent)) {
                // The target is a leaf vertex.
                target_tangent = (target_pos - source_pos).normalize();
            }
            else {
                const SGraphVertexDescriptor target_child = current_path[node + 2];
                target_tangent = (simplified_skeleton_[target_child].cVert - source_pos).normalize();
            }

            source_tangent *= branch_length;
            target_tangent *= branch_length;

            // Hermite curve: P(t) = A*t^3 + B*t^2 + C*t + D.
            const vec3 A = target_tangent + source_tangent + 2 * (source_pos - target_pos);
            const vec3 B = 3 * (target_pos - source_pos) - 2 * source_tangent - target_tangent;
            const vec3 C = source_tangent;
            const vec3 D = source_pos;

            // Radius at the start of the segment. The radius at the target is
            // set to the same value (the radius changes only between segments).
            const SGraphEdgeDescriptor current_edge = edge(source_v, target_v, simplified_skeleton_).first;
            double source_radius = simplified_skeleton_[current_edge].nRadius;
            const double target_radius = source_radius;
            const SGraphVertexDescriptor source_parent = simplified_skeleton_[source_v].nParent;
            if (source_parent != source_v) {
                const SGraphEdgeDescriptor parent_edge = edge(source_parent, source_v, simplified_skeleton_).first;
                source_radius = simplified_skeleton_[parent_edge].nRadius;
            }

            const int num_slices = segment_slices.back();
            const double radius_step = (source_radius - target_radius) / num_slices;

            // Sample the curve. Consecutive duplicate points are skipped,
            // which can happen for very short (tiny) cylinders.
            for (int n = 0; n < num_slices; ++n) {
                const double t = static_cast<double>(n) / num_slices;
                const vec3 point = A * t * t * t + B * t * t + C * t + D;

                if (n == 0) {
                    interpolated_points.push_back(point);
                    interpolated_radii.push_back(source_radius - n * radius_step);
                }
                else {
                    const vec3& previous = interpolated_points.back();
                    if (distance2(previous, point) > epsilon<float>() * 10) {
                        interpolated_points.push_back(point);
                        interpolated_radii.push_back(source_radius - n * radius_step);
                    }
                }
            }
        }

        // A path with a single vertex (or no sample) cannot form a cylinder.
        if (interpolated_points.empty())
            continue;

        // Append the true end vertex if it is not already the last sample.
        const SGraphVertexDescriptor end_v = current_path.back();
        const vec3& previous = interpolated_points.back();
        const vec3& end_point = simplified_skeleton_[end_v].cVert;
        if (distance2(previous, end_point) > epsilon<float>() * 10) {
            interpolated_points.push_back(end_point);
            interpolated_radii.push_back(0);
        }

        if (interpolated_points.size() < 2)
            continue; // Too few points to construct a cylinder.

        // Add the smoothed vertices.
        std::vector<SGraphVertexDescriptor> path_vertices;
        for (std::size_t i = 0; i < interpolated_points.size(); ++i) {
            SGraphVertexProp vertex_prop;
            vertex_prop.cVert = interpolated_points[i];
            vertex_prop.radius = interpolated_radii[i];
            const SGraphVertexDescriptor v = add_vertex(vertex_prop, smoothed_skeleton_);
            path_vertices.push_back(v);
        }

        // Connect consecutive vertices with edges.
        for (std::size_t i = 0; i + 1 < path_vertices.size(); ++i) {
            add_edge(path_vertices[i], path_vertices[i + 1], SGraphEdgeProp(), smoothed_skeleton_);
        }
    }

    return true;
}


bool Skeleton::compute_branch_radius()
{
    // Associate cloud points with the branch they belong to.
    if (!quiet_)
        std::cout << "step 1: assign points to corresponding branch edges" << std::endl;
    assign_points_to_edges();

    // The trunk gets a more accurate radius from a cylinder fit.
    if (!quiet_)
        std::cout << "step 2: fit accurate radius to the trunk" << std::endl;
    fit_trunk();

    // All other branches derive their radius from the trunk radius.
    if (!quiet_)
        std::cout << "step 3: adjust the radius for all left branches" << std::endl;
    compute_all_edges_radius(trunk_radius_);

    if (!quiet_)
        std::cout << "finish the branches inflation!" << std::endl;
    return true;
}


bool Skeleton::add_leaves()
{
    if (!quiet_)
        std::cout << "step 1: find leaf vertices in the tree graph" << std::endl;
    std::vector<SGraphVertexDescriptor> leaf_vertices = find_end_vertices();

    if (!quiet_)
        std::cout << "step 2: randomly generate leaves for each leaf vertex" << std::endl;

    // Discard leaves generated by a previous run.
    generated_leaves_.clear();

    // Generate a small cluster of leaves at every skeleton end vertex.
    for (std::size_t i = 0; i < leaf_vertices.size(); ++i) {
        generate_leaves(leaf_vertices.at(i), 0.05);
    }

    if (!quiet_)
        std::cout << "finish adding the leaves!" << std::endl;
    return true;
}


void Skeleton::keep_main_skeleton(Graph* i_Graph, double subtree_Threshold)
{
    // Start from an empty simplified graph.
    simplified_skeleton_.clear();

    // Copy all vertices (and their attributes) to the new graph. The vertex
    // indices are preserved, so parent indices remain valid.
    std::pair<SGraphVertexIterator, SGraphVertexIterator> vp = vertices(*i_Graph);
    for (SGraphVertexIterator iter = vp.first; iter != vp.second; ++iter) {
        SGraphVertexProp vertex_prop;
        vertex_prop.cVert = (*i_Graph)[*iter].cVert;
        vertex_prop.nParent = (*i_Graph)[*iter].nParent;
        vertex_prop.lengthOfSubtree = (*i_Graph)[*iter].lengthOfSubtree;
        add_vertex(vertex_prop, simplified_skeleton_);
    }

    // Depth-first traversal from the root. An edge is kept if the subtree
    // below the child is large enough compared to the subtree at the parent.
    std::vector<SGraphVertexDescriptor> stack;
    stack.push_back(root_vertex_);
    while (!stack.empty()) {
        const SGraphVertexDescriptor current_v = stack.back();
        stack.pop_back();

        std::pair<SGraphAdjacencyIterator, SGraphAdjacencyIterator> adjacent = adjacent_vertices(current_v, *i_Graph);
        for (SGraphAdjacencyIterator iter = adjacent.first; iter != adjacent.second; ++iter) {
            if (*iter == (*i_Graph)[current_v].nParent)
                continue; // Skip the parent edge.

            const double child_length = std::sqrt((*i_Graph)[current_v].cVert.distance2((*i_Graph)[*iter].cVert));
            const double subtree_ratio =
                ((*i_Graph)[*iter].lengthOfSubtree + child_length) / (*i_Graph)[current_v].lengthOfSubtree;

            if (subtree_ratio >= subtree_Threshold) {
                // Copy the edge attributes to the simplified graph.
                const SGraphEdgeDescriptor source_edge = edge(*iter, current_v, *i_Graph).first;
                SGraphEdgeProp edge_prop;
                edge_prop.nWeight = (*i_Graph)[source_edge].nWeight;
                edge_prop.nRadius = (*i_Graph)[source_edge].nRadius;
                edge_prop.vecPoints = (*i_Graph)[source_edge].vecPoints;

                const SGraphVertexDescriptor source_vertex = source(source_edge, *i_Graph);
                const SGraphVertexDescriptor target_vertex = target(source_edge, *i_Graph);
                add_edge(source_vertex, target_vertex, edge_prop, simplified_skeleton_);

                stack.push_back(*iter);
            }
        }
    }

    // Recompute the attributes that depend on the simplified topology.
    compute_length_of_subtree(&simplified_skeleton_, root_vertex_);
    compute_graph_edges_weight(&simplified_skeleton_);
    compute_all_edges_radius(trunk_radius_);
}


void Skeleton::merge_collapsed_edges()
{
    // Repeatedly scan all vertices and merge edges until the graph no longer
    // changes. The order of the scan matters for the resulting topology and
    // is therefore kept exactly as in the original implementation.
    std::pair<SGraphVertexIterator, SGraphVertexIterator> vp = vertices(simplified_skeleton_);
    bool changed = true;
    while (changed) {
        changed = false;
        for (SGraphVertexIterator iter = vp.first; iter != vp.second; ++iter) {
            const SGraphVertexDescriptor vertex_d = *iter;

            // A branch point (or the root) can have overlapping children.
            if ((out_degree(vertex_d, simplified_skeleton_) > 2) ||
                ((simplified_skeleton_[vertex_d].nParent == vertex_d) &&
                 (out_degree(vertex_d, simplified_skeleton_) > 1))) {
                if (check_overlap_child_vertex(&simplified_skeleton_, vertex_d))
                    changed = true;
            }
            // A non-root vertex with exactly one child may be redundant.
            else if ((out_degree(vertex_d, simplified_skeleton_) == 2) &&
                     (simplified_skeleton_[vertex_d].nParent != vertex_d)) {
                if (check_single_child_vertex(&simplified_skeleton_, vertex_d))
                    changed = true;
            }
        }
    }

    // Recompute the attributes that depend on the simplified topology.
    compute_length_of_subtree(&simplified_skeleton_, root_vertex_);
    compute_graph_edges_weight(&simplified_skeleton_);
    compute_all_edges_radius(trunk_radius_);
}


bool Skeleton::check_overlap_child_vertex(Graph* i_Graph, SGraphVertexDescriptor i_dVertex)
{
    double min_merge_value = DBL_MAX;
    std::vector<SGraphVertexDescriptor> children;
    SGraphVertexDescriptor source_vertex;
    SGraphVertexDescriptor target_vertex;

    // Collect all children of the input vertex (i.e., its non-parent neighbors).
    std::pair<SGraphOutEdgeIterator, SGraphOutEdgeIterator> incident = out_edges(i_dVertex, *i_Graph);
    for (SGraphOutEdgeIterator iter = incident.first; iter != incident.second; ++iter) {
        SGraphVertexDescriptor neighbor;
        if (source(*iter, *i_Graph) == i_dVertex)
            neighbor = target(*iter, *i_Graph);
        else if (target(*iter, *i_Graph) == i_dVertex)
            neighbor = source(*iter, *i_Graph);

        if ((*i_Graph)[neighbor].nParent == i_dVertex)
            children.push_back(neighbor);
    }

    // Find the pair of children that can be merged best. Both merge
    // directions are evaluated because the merge value is asymmetric.
    const int num_children = static_cast<int>(children.size());
    for (int i = 0; i < num_children - 1; ++i) {
        for (int j = i + 1; j < num_children; ++j) {
            const SGraphVertexDescriptor child_i = children[i];
            const SGraphVertexDescriptor child_j = children[j];
            const double merge_i_to_j = compute_merge_value(i_Graph, child_i, child_j);
            const double merge_j_to_i = compute_merge_value(i_Graph, child_j, child_i);

            if (merge_i_to_j < merge_j_to_i && merge_i_to_j < min_merge_value) {
                min_merge_value = merge_i_to_j;
                source_vertex = child_i;
                target_vertex = child_j;
            }
            else if (merge_j_to_i < merge_i_to_j && merge_j_to_i < min_merge_value) {
                min_merge_value = merge_j_to_i;
                source_vertex = child_j;
                target_vertex = child_i;
            }
        }
    }

    // A large merge value means the children are too dissimilar; keep both.
    if (min_merge_value > 1.0)
        return false;

    return merge_vertices(i_Graph, source_vertex, target_vertex, 0.5, 0.5);
}


bool Skeleton::check_single_child_vertex(Graph* i_Graph, SGraphVertexDescriptor i_dVertex)
{
    // Find the only child of the current vertex.
    SGraphVertexDescriptor child_vertex;
    std::pair<SGraphOutEdgeIterator, SGraphOutEdgeIterator> incident = out_edges(i_dVertex, *i_Graph);
    for (SGraphOutEdgeIterator iter = incident.first; iter != incident.second; ++iter) {
        SGraphVertexDescriptor neighbor;
        if (source(*iter, *i_Graph) == i_dVertex)
            neighbor = target(*iter, *i_Graph);
        else if (target(*iter, *i_Graph) == i_dVertex)
            neighbor = source(*iter, *i_Graph);

        if ((*i_Graph)[neighbor].nParent == i_dVertex)
            child_vertex = neighbor;
    }

    // Distance from the current vertex to the line through its parent and
    // child. A small distance means the vertex is almost collinear.
    const SGraphVertexDescriptor parent_vertex = (*i_Graph)[i_dVertex].nParent;
    const vec3 parent_pos = (*i_Graph)[parent_vertex].cVert;
    const vec3 current_pos = (*i_Graph)[i_dVertex].cVert;
    const vec3 child_pos = (*i_Graph)[child_vertex].cVert;
    const vec3 cross_product = cross(current_pos - parent_pos, current_pos - child_pos);
    const double distance = cross_product.length() / (parent_pos - child_pos).length();

    // The tolerance is the radius of the edge from the current vertex to its
    // parent.
    const double radius = (*i_Graph)[edge(i_dVertex, parent_vertex, *i_Graph).first].nRadius;
    if (distance >= 1.0 * radius)
        return false;

    // Remove the current vertex and connect its parent directly to its child.
    (*i_Graph)[child_vertex].nParent = parent_vertex;
    (*i_Graph)[parent_vertex].lengthOfSubtree =
        (*i_Graph)[child_vertex].lengthOfSubtree + (parent_pos - child_pos).length();
    clear_vertex(i_dVertex, *i_Graph);

    SGraphEdgeProp edge_prop;
    edge_prop.nWeight =
        ((*i_Graph)[child_vertex].lengthOfSubtree + (*i_Graph)[parent_vertex].lengthOfSubtree) / 2.0;
    edge_prop.nRadius = radius;
    add_edge(child_vertex, parent_vertex, edge_prop, *i_Graph);
    return true;
}


bool Skeleton::merge_vertices(Graph* i_Graph, SGraphVertexDescriptor i_dSource,
                              SGraphVertexDescriptor i_dTarget, double i_wSource,
                              double i_wTarget)
{
    std::set<SGraphVertexDescriptor> group_vertices;
    std::map<SGraphVertexDescriptor, double> adjacent_radii;
    std::pair<SGraphAdjacencyIterator, SGraphAdjacencyIterator> adjacency;

    // Collect all vertices adjacent to either the source or the target.
    adjacency = adjacent_vertices(i_dSource, *i_Graph);
    group_vertices.insert(adjacency.first, adjacency.second);
    adjacency = adjacent_vertices(i_dTarget, *i_Graph);
    group_vertices.insert(adjacency.first, adjacency.second);

    // Determine the radius that each adjacent vertex keeps after the merge.
    for (std::set<SGraphVertexDescriptor>::const_iterator iter = group_vertices.begin();
         iter != group_vertices.end(); ++iter) {
        double radius;
        const bool connected_to_target = edge(*iter, i_dTarget, *i_Graph).second;
        const bool connected_to_source = edge(*iter, i_dSource, *i_Graph).second;

        if (connected_to_target && connected_to_source) {
            // Keep the thicker of the two edges.
            const double source_radius = (*i_Graph)[edge(*iter, i_dSource, *i_Graph).first].nRadius;
            const double target_radius = (*i_Graph)[edge(*iter, i_dTarget, *i_Graph).first].nRadius;
            radius = std::max(source_radius, target_radius);
        }
        else if (connected_to_target) {
            radius = (*i_Graph)[edge(*iter, i_dTarget, *i_Graph).first].nRadius;
        }
        else if (connected_to_source) {
            radius = (*i_Graph)[edge(*iter, i_dSource, *i_Graph).first].nRadius;
        }

        // The original code stores the radius as a float before inserting it
        // into the double-valued map. Keep this conversion: it is part of the
        // numerical behavior of the reconstruction.
        const std::pair<SGraphVertexDescriptor, float> entry(*iter, static_cast<float>(radius));
        adjacent_radii.insert(entry);
    }

    // Create the merged vertex. Its position is a weighted average of the two
    // old vertices (weighted by their subtree lengths if available).
    SGraphVertexProp vertex_prop;
    vertex_prop.nParent = (*i_Graph)[i_dTarget].nParent;
    vertex_prop.lengthOfSubtree =
        std::max((*i_Graph)[i_dSource].lengthOfSubtree, (*i_Graph)[i_dTarget].lengthOfSubtree);

    const vec3 source_pos = (*i_Graph)[i_dSource].cVert;
    const vec3 target_pos = (*i_Graph)[i_dTarget].cVert;
    vec3 new_pos;
    if (vertex_prop.lengthOfSubtree == 0) {
        new_pos = (i_wSource * source_pos + i_wTarget * target_pos) / (i_wSource + i_wTarget);
    }
    else {
        new_pos = i_wSource * source_pos * (*i_Graph)[i_dSource].lengthOfSubtree +
                  i_wTarget * target_pos * (*i_Graph)[i_dTarget].lengthOfSubtree;
        new_pos = new_pos / (i_wSource * (*i_Graph)[i_dSource].lengthOfSubtree +
                             i_wTarget * (*i_Graph)[i_dTarget].lengthOfSubtree);
    }
    vertex_prop.cVert = new_pos;

    // Remove the old vertices and store the merged vertex at the target index.
    clear_vertex(i_dSource, *i_Graph);
    clear_vertex(i_dTarget, *i_Graph);
    (*i_Graph)[i_dTarget] = vertex_prop;

    // Reconnect the surviving neighbors to the merged vertex.
    for (std::set<SGraphVertexDescriptor>::const_iterator iter = group_vertices.begin();
         iter != group_vertices.end(); ++iter) {
        if ((i_dSource == *iter) || (i_dTarget == *iter))
            continue;

        SGraphEdgeProp edge_prop;
        edge_prop.nRadius = adjacent_radii.find(*iter)->second;
        add_edge(i_dTarget, *iter, edge_prop, *i_Graph);

        // Re-parent children of the removed source vertex.
        if (((*i_Graph)[*iter].nParent == i_dSource) || ((*i_Graph)[*iter].nParent == i_dTarget))
            (*i_Graph)[*iter].nParent = i_dTarget;

        const SGraphVertexDescriptor parent_vertex = (*i_Graph)[*iter].nParent;
        edge_prop.nWeight =
            (vertex_prop.lengthOfSubtree + (*i_Graph)[parent_vertex].lengthOfSubtree) / 2.0;
    }

    return true;
}


void Skeleton::compute_delaunay_weight()
{
    // The Delaunay edge weight is the squared length of the edge. (This is
    // what the rest of the pipeline expects; do not replace it by `length()`.)
    std::pair<SGraphEdgeIterator, SGraphEdgeIterator> ep = edges(delaunay_);
    for (SGraphEdgeIterator iter = ep.first; iter != ep.second; ++iter) {
        const SGraphVertexDescriptor vertex1 = source(*iter, delaunay_);
        const SGraphVertexDescriptor vertex2 = target(*iter, delaunay_);
        const vec3 position1 = delaunay_[vertex1].cVert;
        const vec3 position2 = delaunay_[vertex2].cVert;
        delaunay_[*iter].nWeight = position2.distance2(position1);
    }
}


void Skeleton::compute_root_vertex(Graph* i_Graph)
{
    if (!i_Graph) {
        std::cout << "first create the graph!" << std::endl;
        return;
    }

    // The root is the lowest vertex (smallest z coordinate).
    std::pair<SGraphVertexIterator, SGraphVertexIterator> vp = vertices(*i_Graph);
    SGraphVertexDescriptor root = *(vp.first);
    for (SGraphVertexIterator iter = vp.first; iter != vp.second; ++iter) {
        const vec3 current_pos = (*i_Graph)[root].cVert;
        const vec3 other_pos = (*i_Graph)[*iter].cVert;
        if (other_pos.z < current_pos.z)
            root = *iter;
    }

    root_vertex_ = root;
}


void Skeleton::compute_length_of_subtree(Graph* i_Graph, SGraphVertexDescriptor i_dVertex)
{
    (*i_Graph)[i_dVertex].lengthOfSubtree = 0.0;

    // Recurse into all children (i.e., all neighbors except the parent).
    std::pair<SGraphAdjacencyIterator, SGraphAdjacencyIterator> adjacency =
        adjacent_vertices(i_dVertex, *i_Graph);
    for (SGraphAdjacencyIterator iter = adjacency.first; iter != adjacency.second; ++iter) {
        if (*iter == (*i_Graph)[i_dVertex].nParent)
            continue;

        compute_length_of_subtree(i_Graph, *iter);

        const vec3 child_pos = (*i_Graph)[*iter].cVert;
        const vec3 current_pos = (*i_Graph)[i_dVertex].cVert;
        const double distance = std::sqrt(current_pos.distance2(child_pos));
        const double child_length = (*i_Graph)[*iter].lengthOfSubtree + distance;

        if (i_Graph == &mst_) {
            // For the MST, the subtree length is the sum of all child lengths.
            (*i_Graph)[i_dVertex].lengthOfSubtree += child_length;
        }
        else if (i_Graph == &simplified_skeleton_) {
            // For the simplified graph, use the longest path to better
            // represent the branch radius.
            if ((*i_Graph)[i_dVertex].lengthOfSubtree < child_length)
                (*i_Graph)[i_dVertex].lengthOfSubtree = child_length;
        }
    }
}


void Skeleton::compute_graph_edges_weight(Graph* i_Graph)
{
    // The edge weight is the average subtree length of its two end vertices.
    std::pair<SGraphEdgeIterator, SGraphEdgeIterator> ep = edges(*i_Graph);
    for (SGraphEdgeIterator iter = ep.first; iter != ep.second; ++iter) {
        const double subtree_weight =
            (*i_Graph)[source(*iter, *i_Graph)].lengthOfSubtree +
            (*i_Graph)[target(*iter, *i_Graph)].lengthOfSubtree;
        (*i_Graph)[*iter].nWeight = subtree_weight / 2.0;
    }
}


void Skeleton::compute_all_edges_radius(double trunkRadius)
{
    // Use the first edge at the root as the trunk edge.
    SGraphEdgeDescriptor trunk_edge;
    std::pair<SGraphOutEdgeIterator, SGraphOutEdgeIterator> incident =
        out_edges(root_vertex_, simplified_skeleton_);
    for (SGraphOutEdgeIterator iter = incident.first; iter != incident.second; ++iter) {
        trunk_edge = *iter;
        break;
    }

    // Scale all radii according to the edge weights. The exponent 1.1 is part
    // of the original reconstruction method.
    const double average_radius = trunkRadius / pow(simplified_skeleton_[trunk_edge].nWeight, 1.1);
    std::pair<SGraphEdgeIterator, SGraphEdgeIterator> ep = edges(simplified_skeleton_);
    for (SGraphEdgeIterator iter = ep.first; iter != ep.second; ++iter) {
        simplified_skeleton_[*iter].nRadius =
            pow(simplified_skeleton_[*iter].nWeight, 1.1) * average_radius;
    }
}


double Skeleton::compute_merge_value(Graph* i_Graph, SGraphVertexDescriptor i_dSource,
                                     SGraphVertexDescriptor i_dTarget)
{
    // The two vertices must share the same parent.
    assert((*i_Graph)[i_dSource].nParent == (*i_Graph)[i_dTarget].nParent);

    // Compute the merge value from the source vertex to the target vertex.
    const SGraphVertexDescriptor parent_vertex = (*i_Graph)[i_dSource].nParent;
    vec3 source_direction = (*i_Graph)[i_dSource].cVert - (*i_Graph)[parent_vertex].cVert;
    vec3 target_direction = (*i_Graph)[i_dTarget].cVert - (*i_Graph)[parent_vertex].cVert;
    const double source_length = source_direction.length();
    const double target_length = target_direction.length();
    source_direction.normalize();
    target_direction.normalize();
    const double alpha = dot(source_direction, target_direction);
    const double target_radius = (*i_Graph)[edge(i_dTarget, parent_vertex, *i_Graph).first].nRadius;

    // Only merge if the angle is smaller than ~25 degrees and the lengths are
    // comparable (ratio between 0.5 and 2).
    if (alpha > 0.9) {
        if (source_length / target_length >= 0.5 && source_length / target_length <= 2)
            return source_length * sin(acos(alpha)) / target_radius;
    }

    // Too large an angle (or too different lengths): do not merge.
    return DBL_MAX;
}


std::vector<Vector3D> Skeleton::centralize_main_points(PointCloud* cloud)
{
    if (!quiet_)
        std::cout << "start centralizing the main-branch points" << std::endl;

    // Copy the input points into a plain array and build a kd-tree over them.
    const int num_points = cloud->n_vertices();

    delete[] cloud_points_;
    cloud_points_ = new Vector3D[num_points];

    PointCloud::VertexProperty<vec3> points = cloud->get_vertex_property<vec3>("v:point");
    int count = 0;
    for (auto v : cloud->vertices()) {
        cloud_points_[count].x = points[v].x;
        cloud_points_[count].y = points[v].y;
        cloud_points_[count].z = points[v].z;
        ++count;
    }

    delete kd_tree_;
    kd_tree_ = new KdTree(cloud_points_, num_points, 16);

    // Estimate the density around every point. The query radius shrinks with
    // the distance from the root: the trunk is sampled more densely than the
    // crown.
    std::vector<double> density_list;
    std::vector<Vector3D> vertices;
    obtain_initial_radius(cloud);

    for (int i = 0; i < num_points; ++i) {
        const Vector3D current_point = cloud_points_[i];
        double density = 0.0;

        // `normalize()` on the temporary returns its length.
        const double distance = (current_point - root_position_).normalize();
        const double threshold = trunk_radius_ * (1 - distance / bounding_distance_); // query radius

        kd_tree_->queryRange(current_point, threshold, true);
        const int neighbour_count = kd_tree_->getNOfFoundNeighbours();
        if (threshold != 0)
            density = neighbour_count / threshold;
        density_list.push_back(density);
    }

    // Decide for each point whether it should be moved to the local centroid.
    const double epsilon_ratio = 0.5;
    for (int j = 0; j < num_points; ++j) {
        const Vector3D current_point = cloud_points_[j];
        const double distance = (current_point - root_position_).normalize();

        if (distance != 0) { // the point is not the root
            // Only points close to the root can be centralized.
            if (distance < epsilon_ratio * bounding_distance_) {
                const double point_density = density_list[j];
                double density_difference = 0.0;
                Vector3D point_sum(0, 0, 0);

                const double threshold = trunk_radius_ * (1 - distance / bounding_distance_);
                kd_tree_->queryRange(current_point, threshold, true);
                const int neighbour_count = kd_tree_->getNOfFoundNeighbours();

                for (int np = 0; np < neighbour_count; ++np) {
                    const int point_index = kd_tree_->getNeighbourPositionIndex(np);
                    const double neighbour_density = density_list[point_index];
                    const Vector3D neighbour_point = cloud_points_[point_index];

                    point_sum += neighbour_point;
                    // Keep the original `abs` call: replacing it by a
                    // floating-point absolute value would change the results.
                    density_difference += abs(neighbour_density - point_density);
                }

                // Average the density difference and the point position.
                density_difference = density_difference / neighbour_count;
                // The original implementation divides by the neighbour count
                // twice; this normalization is intentional.
                density_difference = density_difference / neighbour_count;
                point_sum = point_sum / neighbour_count;

                // If the local density is sufficiently uniform, replace the
                // point by the centroid of its neighborhood.
                if (density_difference < 0.6) {
                    vertices.push_back(point_sum);
                    continue;
                }
            }
        }

        vertices.push_back(current_point);
    }

    return vertices;
}


void Skeleton::obtain_initial_radius(PointCloud* cloud)
{
    // Find the lowest point, which defines the root position.
    vec3 lowest(0, 0, FLT_MAX);
    PointCloud::VertexProperty<vec3> points = cloud->get_vertex_property<vec3>("v:point");
    for (auto v : cloud->vertices()) {
        const vec3 position = points[v];
        if (position.z < lowest.z)
            lowest = position;
    }
    root_position_.x = lowest.x;
    root_position_.y = lowest.y;
    root_position_.z = lowest.z;

    if (!quiet_)
        std::cout << "the root vertex coordinate is:" << std::endl;
    if (!quiet_)
        std::cout << root_position_.x << " " << root_position_.y << " " << root_position_.z << "\n" << std::endl;

    // Compute the tree height and the largest distance from the root.
    for (auto v : cloud->vertices()) {
        const vec3 position = points[v];
        if ((position.z - lowest.z) > tree_height_)
            tree_height_ = position.z - lowest.z;
        if (std::sqrt(position.distance2(lowest)) > bounding_distance_)
            bounding_distance_ = std::sqrt(position.distance2(lowest));
    }

    // Collect all points that lie within 2% of the tree height.
    std::vector<vec3> trunk_points;
    const double z_band_ratio = 0.02;
    for (auto v : cloud->vertices()) {
        const vec3 position = points[v];
        if ((position.z - lowest.z) <= z_band_ratio * tree_height_)
            trunk_points.push_back(position);
    }

    // Project the trunk points onto the xy-plane and compute their bounding box.
    double min_x = DBL_MAX;
    double max_x = -DBL_MAX;
    double min_y = DBL_MAX;
    double max_y = -DBL_MAX;
    for (std::size_t i = 0; i < trunk_points.size(); ++i) {
        if (min_x > trunk_points[i].x)
            min_x = trunk_points[i].x;
        if (max_x < trunk_points[i].x)
            max_x = trunk_points[i].x;
        if (min_y > trunk_points[i].y)
            min_y = trunk_points[i].y;
        if (max_y < trunk_points[i].y)
            max_y = trunk_points[i].y;
    }

    // The initial radius is half the larger side of the bounding box.
    trunk_radius_ = std::max((max_x - min_x), (max_y - min_y)) / 2.0;
    if (!quiet_)
        std::cout << "the initial radius is:" << std::endl;
    if (!quiet_)
        std::cout << trunk_radius_ << "\n" << std::endl;
}


void Skeleton::assign_points_to_edges()
{
    // The kd-tree is required to query the points near each branch.
    if (!kd_tree_) {
        if (!quiet_)
            std::cout << "wrong in KD tree construction!" << std::endl;
        return;
    }

    // For each edge, collect the cloud points that lie inside its cylinder.
    std::pair<SGraphEdgeIterator, SGraphEdgeIterator> ep = edges(simplified_skeleton_);
    for (SGraphEdgeIterator iter = ep.first; iter != ep.second; ++iter) {
        const SGraphEdgeDescriptor current_edge = *iter;
        simplified_skeleton_[current_edge].vecPoints.clear();
        const double current_radius = simplified_skeleton_[current_edge].nRadius;

        // Orient the edge from parent to child.
        SGraphVertexDescriptor source_v, target_v;
        if (source(current_edge, simplified_skeleton_) ==
            simplified_skeleton_[target(current_edge, simplified_skeleton_)].nParent) {
            source_v = source(current_edge, simplified_skeleton_);
            target_v = target(current_edge, simplified_skeleton_);
        }
        else {
            source_v = target(current_edge, simplified_skeleton_);
            target_v = source(current_edge, simplified_skeleton_);
        }

        const Vector3D source_pos(simplified_skeleton_[source_v].cVert.x,
                                  simplified_skeleton_[source_v].cVert.y,
                                  simplified_skeleton_[source_v].cVert.z);
        const Vector3D target_pos(simplified_skeleton_[target_v].cVert.x,
                                  simplified_skeleton_[target_v].cVert.y,
                                  simplified_skeleton_[target_v].cVert.z);

        // Query a cylinder of radius 3.5 * current_radius around the edge.
        kd_tree_->queryLineIntersection(source_pos, target_pos, 3.5 * current_radius, true, true);
        const int neighbour_count = kd_tree_->getNOfFoundNeighbours();

        for (int i = 0; i < neighbour_count; ++i) {
            const int point_index = kd_tree_->getNeighbourPositionIndex(i);
            const Vector3D point = cloud_points_[point_index];

            Vector3D point_direction = point - source_pos;
            Vector3D cylinder_direction = target_pos - source_pos;
            const double point_length = point_direction.normalize();
            const double cylinder_length = cylinder_direction.normalize();
            const double cos_alpha = Vector3D::dotProduct(cylinder_direction, point_direction);

            // Keep the point if it projects onto the segment (angle < 90
            // degrees and projection shorter than the cylinder axis).
            if (cos_alpha >= 0 && point_length * cos_alpha <= cylinder_length)
                simplified_skeleton_[current_edge].vecPoints.push_back(point_index);
        }
    }
}


void Skeleton::fit_trunk()
{
    // The trunk is the first edge incident to the root.
    SGraphEdgeDescriptor trunk_edge;
    std::pair<SGraphOutEdgeIterator, SGraphOutEdgeIterator> incident =
        out_edges(root_vertex_, simplified_skeleton_);
    for (SGraphOutEdgeIterator iter = incident.first; iter != incident.second; ++iter) {
        trunk_edge = *iter;
        break;
    }

    // Fitting is skipped if too few points are attached to the trunk.
    const std::size_t point_count = simplified_skeleton_[trunk_edge].vecPoints.size();
    if (point_count <= 20) {
        if (!quiet_)
            std::cout << "the least squares fails because of not enough points!" << std::endl;
        return;
    }

    // Orient the trunk edge from parent to child.
    SGraphVertexDescriptor source_v, target_v;
    if (source(trunk_edge, simplified_skeleton_) ==
        simplified_skeleton_[target(trunk_edge, simplified_skeleton_)].nParent) {
        source_v = source(trunk_edge, simplified_skeleton_);
        target_v = target(trunk_edge, simplified_skeleton_);
    }
    else {
        source_v = target(trunk_edge, simplified_skeleton_);
        target_v = source(trunk_edge, simplified_skeleton_);
    }

    // Collect the attached points and compute their principal axes.
    Vector3D top_point(0.0, 0.0, -FLT_MAX);
    Vector3D bottom_point(0.0, 0.0, FLT_MAX);

    PrincipalAxes<3, double> pca;
    pca.begin();

    std::vector<std::vector<double> > point_list;
    for (std::size_t np = 0; np < point_count; ++np) {
        const int point_index = simplified_skeleton_[trunk_edge].vecPoints.at(np);
        const Vector3D& point = cloud_points_[point_index];
        pca.add_point(dvec3(point.x, point.y, point.z));

        // Each entry is [x, y, z, weight]; the initial weight is 1.
        std::vector<double> entry;
        entry.push_back(point.x);
        entry.push_back(point.y);
        entry.push_back(point.z);
        entry.push_back(1.0);
        point_list.push_back(entry);

        if (point.z < bottom_point.z)
            bottom_point = point;
        if (point.z > top_point.z)
            top_point = point;
    }
    pca.end();

    // Build an initial cylinder from the principal axis and the extreme
    // points along it.
    const auto& center = pca.center();
    const Vector3D mean_point(center.x, center.y, center.z);
    const auto& eigen_vector = pca.axis(0); // largest eigenvector
    Vector3D direction(eigen_vector.x, eigen_vector.y, eigen_vector.z);
    if (direction.z < 0)
        direction = -direction;

    Vector3D top_direction = top_point - mean_point;
    Vector3D bottom_direction = bottom_point - mean_point;
    const float top_length = top_direction.normalize();
    const float bottom_length = bottom_direction.normalize();
    const double cosine_top = Vector3D::dotProduct(direction, top_direction);
    const double cosine_bottom = Vector3D::dotProduct(direction, bottom_direction);

    Vector3D source_pos = mean_point + bottom_length * cosine_bottom * direction;
    Vector3D target_pos = mean_point + top_length * cosine_top * direction;
    Cylinder cylinder(source_pos, target_pos, simplified_skeleton_[trunk_edge].nRadius);

    // First (unweighted) non-linear least-squares fit.
    if (!cylinder.LeastSquaresFit(point_list.begin(), point_list.end())) {
        if (!quiet_)
            std::cout << "the non linear least squares is unsuccessful!" << std::endl;
        return;
    }

    Vector3D adjusted_source = cylinder.GetAxisPosition1();
    Vector3D adjusted_target = cylinder.GetAxisPosition2();
    double adjusted_radius = cylinder.GetRadius();

    // Prepare the weighted fit: points close to the cylinder surface get a
    // higher weight than outliers.
    cylinder.SetAxisPosition1(adjusted_source);
    cylinder.SetAxisPosition2(adjusted_target);
    cylinder.SetRadius(adjusted_radius);

    double max_distance = -DBL_MAX;
    std::vector<double> distances;
    for (std::size_t np = 0; np < point_count; ++np) {
        const Vector3D point(point_list[np][0], point_list[np][1], point_list[np][2]);

        // Distance from the point to the line through source and target.
        double distance = (Vector3D::crossProduct(point - adjusted_source, point - adjusted_target)).normalize() /
                          ((adjusted_source - adjusted_target).normalize());

        // Keep the original `abs` call for identical results.
        distance = abs(distance - adjusted_radius);
        if (distance > max_distance)
            max_distance = distance;
        distances.push_back(distance);
    }

    // Update the weights: a point on the cylinder gets weight 1, the farthest
    // point gets weight 0.
    for (std::size_t np = 0; np < point_count; ++np)
        point_list[np][3] = 1.0 - distances[np] / max_distance;

    // Second (weighted) non-linear least-squares fit.
    if (cylinder.LeastSquaresFit(point_list.begin(), point_list.end())) {
        if (!quiet_)
            std::cout << "successfully conduct the non linear least squares!" << std::endl;
        adjusted_source = cylinder.GetAxisPosition1();
        adjusted_target = cylinder.GetAxisPosition2();
        adjusted_radius = cylinder.GetRadius();
    }

    // Truncate the fitted cylinder to the extent of the original points.
    Vector3D axis = adjusted_target - adjusted_source;
    Vector3D source_direction = source_pos - adjusted_source;
    Vector3D target_direction = target_pos - adjusted_source;
    axis.normalize();
    const float source_length = source_direction.normalize();
    const float target_length = target_direction.normalize();
    const double alpha_source = Vector3D::dotProduct(axis, source_direction);
    const double alpha_target = Vector3D::dotProduct(axis, target_direction);

    const Vector3D new_source = adjusted_source + source_length * alpha_source * axis;
    const Vector3D new_target = adjusted_source + target_length * alpha_target * axis;

    simplified_skeleton_[source_v].cVert = vec3(new_source.x, new_source.y, new_source.z);
    simplified_skeleton_[target_v].cVert = vec3(new_target.x, new_target.y, new_target.z);
    simplified_skeleton_[trunk_edge].nRadius = adjusted_radius;
    trunk_radius_ = adjusted_radius;
}


std::vector<SGraphVertexDescriptor> Skeleton::find_end_vertices()
{
    std::vector<SGraphVertexDescriptor> end_vertices;

    // An end vertex has degree 1 and is not the root.
    std::pair<SGraphVertexIterator, SGraphVertexIterator> vp = vertices(simplified_skeleton_);
    for (SGraphVertexIterator iter = vp.first; iter != vp.second; ++iter) {
        if (out_degree(*iter, simplified_skeleton_) == 1) {
            if (*iter != simplified_skeleton_[*iter].nParent)
                end_vertices.push_back(*iter);
        }
    }

    return end_vertices;
}


void Skeleton::generate_leaves(SGraphVertexDescriptor i_LeafVertex, double leafsize_Factor)
{
    // IMPORTANT: the order of the random_float() calls below defines the
    // generated leaf pattern. Do not reorder them.

    // Random number of leaves in [1, 10].
    const int density = static_cast<int>(ceil(random_float() * 10));
    const double radius = 0.2 / log(static_cast<float>(num_edges(simplified_skeleton_)));

    // Position of the current end vertex and its parent.
    const vec3 current_pos = simplified_skeleton_[i_LeafVertex].cVert;
    const SGraphVertexDescriptor parent_vertex = simplified_skeleton_[i_LeafVertex].nParent;
    const vec3 parent_pos = simplified_skeleton_[parent_vertex].cVert;

    // Grow the leaves slightly beyond the end vertex.
    const vec3 end_pos = current_pos - (random_float() / 2.0) * ((current_pos - parent_pos).normalize());

    for (int i = 0; i < density; ++i) {
        // Random leaf direction.
        vec3 leaf_direction((random_float() - 0.5) / 0.5,
                            (random_float() - 0.5) / 0.5,
                            (random_float() - 0.5) / 0.5);
        leaf_direction = leaf_direction.normalize();

        const double distance = random_float() * radius;
        const vec3 leaf_pos = end_pos + leaf_direction * distance;

        // Leaf normal: perpendicular to the growth direction.
        const vec3 parent_to_leaf = (leaf_pos - parent_pos).normalize();
        const vec3 normal = (cross(parent_to_leaf, leaf_direction)).normalize();

        Leaf leaf;
        leaf.cPos = leaf_pos;
        leaf.cDir = leaf_direction;

        // Randomly perturb the normal a little.
        const vec3 delta((random_float() - 0.5) / 0.5,
                         (random_float() - 0.5) / 0.5,
                         (random_float() - 0.5) / 0.5);
        leaf.cNormal = (normal + random_float() * delta * 0.5).normalize();

        leaf.pSource = i_LeafVertex;
        leaf.nLength = bounding_distance_ * leafsize_Factor;
        leaf.nRad = leaf.nLength / 5;
        generated_leaves_.push_back(leaf);
    }
}


void Skeleton::get_graph_for_smooth(std::vector<Path>& pathList)
{
    pathList.clear();

    // Start with a path containing only the root vertex.
    Path current_path;
    current_path.push_back(root_vertex_);
    pathList.push_back(current_path);

    // Grow the paths one by one. For each path, follow the thickest child and
    // start a new path for every other child.
    std::size_t cursor = 0;
    while (cursor < pathList.size()) {
        current_path = pathList[cursor];
        const SGraphVertexDescriptor end_vertex = current_path.back();

        // A path is complete when it reaches a leaf.
        if ((out_degree(end_vertex, simplified_skeleton_) == 1) &&
            (end_vertex != simplified_skeleton_[end_vertex].nParent)) {
            ++cursor;
            continue;
        }

        // Find the thickest child; remember all other children.
        double max_radius = -1;
        bool found_first = false;
        SGraphVertexDescriptor fattest_child;
        std::vector<SGraphVertexDescriptor> other_children;

        std::pair<SGraphAdjacencyIterator, SGraphAdjacencyIterator> adjacent =
            adjacent_vertices(end_vertex, simplified_skeleton_);
        for (SGraphAdjacencyIterator iter = adjacent.first; iter != adjacent.second; ++iter) {
            if (*iter == simplified_skeleton_[end_vertex].nParent)
                continue; // Skip the parent.

            const SGraphEdgeDescriptor current_edge = edge(end_vertex, *iter, simplified_skeleton_).first;
            const double radius = simplified_skeleton_[current_edge].nRadius;

            if (max_radius < radius) {
                max_radius = radius;
                // The previous thickest child (if any) becomes a new path.
                if (found_first)
                    other_children.push_back(fattest_child);
                else
                    found_first = true;
                fattest_child = *iter;
            }
            else {
                other_children.push_back(*iter);
            }
        }

        // The non-thickest children each start a new path at this vertex.
        for (std::size_t i = 0; i < other_children.size(); ++i) {
            Path new_path;
            new_path.push_back(end_vertex);
            new_path.push_back(other_children[i]);
            pathList.push_back(new_path);
        }

        // Continue the current path through the thickest child.
        pathList[cursor].push_back(fattest_child);
    }
}


bool Skeleton::reconstruct_branches(const PointCloud* cloud, SurfaceMesh* mesh)
{
    if (!cloud) {
        std::cout << "point cloud does not exist" << std::endl;
        return false;
    }

    // 1. Build the Delaunay graph.
    if (!build_delaunay(cloud)) {
        std::cerr << "failed Delaunay Triangulation" << std::endl;
        return false;
    }

    // 2. Extract the minimum spanning tree.
    if (!extract_mst()) {
        std::cerr << "failed extracting MST" << std::endl;
        return false;
    }

    // 3. Simplify the tree skeleton.
    if (!simplify_skeleton()) {
        std::cerr << "failed skeleton simplification" << std::endl;
        return false;
    }

    // 4. Estimate the branch radii.
    if (!compute_branch_radius()) {
        std::cerr << "failed computing branch radius" << std::endl;
        return false;
    }

    // 5. Smooth the skeleton.
    if (!smooth_skeleton()) {
        std::cerr << "failed smoothing branches" << std::endl;
        return false;
    }

    // 6. Extract the final surface model.
    if (!extract_branch_surfaces(mesh)) {
        std::cerr << "failed extracting branches" << std::endl;
        return false;
    }

    return true;
}


std::vector<Skeleton::Branch> Skeleton::get_branches_parameters() const
{
    std::vector<Branch> branches;

    // `visited` is a traversal helper. It is mutated here even though the
    // method is logically const, hence the cast.
    Graph& graph = *(const_cast<Graph*>(&smoothed_skeleton_));

    if (boost::num_edges(smoothed_skeleton_) == 0)
        return branches;

    // Reset the traversal flags.
    std::pair<SGraphVertexIterator, SGraphVertexIterator> vi = boost::vertices(graph);
    for (SGraphVertexIterator iter = vi.first; iter != vi.second; ++iter) {
        SGraphVertexProp& vertex_prop = graph[*iter];
        vertex_prop.visited = false;
    }

    // Every unvisited end vertex starts a new branch. Follow the chain of
    // unvisited neighbors until the other end of the branch is reached.
    for (SGraphVertexIterator iter = vi.first; iter != vi.second; ++iter) {
        SGraphVertexDescriptor current_vertex = *iter;
        SGraphVertexProp& vertex_prop = graph[current_vertex];

        const auto degree = boost::degree(current_vertex, graph);
        if (vertex_prop.visited)
            continue;
        if (degree != 1)
            continue;

        Branch branch;
        vertex_prop.visited = true;

        if (branch.points.empty() ||
            easy3d::distance(branch.points.back(), vertex_prop.cVert) >= epsilon<float>()) {
            branch.points.push_back(vertex_prop.cVert);
            branch.radii.push_back(vertex_prop.radius);
        }

        bool reached_end = false;
        do {
            std::pair<SGraphAdjacencyIterator, SGraphAdjacencyIterator> adjacent =
                boost::adjacent_vertices(current_vertex, smoothed_skeleton_);
            for (SGraphAdjacencyIterator neighbor = adjacent.first; neighbor != adjacent.second; ++neighbor) {
                const SGraphVertexDescriptor next_vertex = *neighbor;
                SGraphVertexProp& next_prop = graph[next_vertex];

                if (next_prop.visited)
                    continue;

                if (branch.points.empty() ||
                    easy3d::distance(branch.points.back(), next_prop.cVert) >= epsilon<float>()) {
                    branch.points.push_back(next_prop.cVert);
                    branch.radii.push_back(next_prop.radius);
                }

                current_vertex = next_vertex;
                next_prop.visited = true;

                if (boost::degree(current_vertex, graph) == 1) {
                    reached_end = true;
                    break;
                }
            }
        } while (!reached_end);

        branches.push_back(branch);
    }

    return branches;
}


// Tessellate one branch as a generalized cylinder: a sequence of circular
// cross-sections connected by quads (two triangles each).
void Skeleton::add_generalized_cylinder_to_model(SurfaceMesh* mesh, const Branch& branch, int slices)
{
    const std::vector<double>& radius = branch.radii;
    const std::vector<vec3>& points = branch.points;

    if (points.size() < 2) {
        // Too few points to represent a generalized cylinder.
        return;
    }

    typedef std::vector<SurfaceMesh::Vertex> CrossSection;
    std::vector<CrossSection> crosssections;
    vec3 perp;

    // Create one cross-section for every point except the last one.
    for (std::size_t np = 0; np < points.size() - 1; ++np) {
        const vec3 s = points[np];
        const vec3 t = points[np + 1];
        if (has_nan(s) || has_nan(t))
            std::cerr << "file: " << __FILE__ << "\t" << "line: " << __LINE__ << "\n"
                      << "\ts: " << s << ";  t: " << t << std::endl;
        const double r = radius[np];

        // Find a vector perpendicular to the branch direction. For the first
        // section any perpendicular works; for the following ones the previous
        // perpendicular is projected onto the new plane, which keeps the
        // cross-sections aligned and avoids twisting.
        const vec3 offset = t - s;
        const vec3 axis = normalize(offset);
        if (np == 0) {
            vec3 tmp = orthogonal(axis);
            tmp.normalize();
            perp = tmp;
            if (has_nan(perp))
                std::cerr << "file: " << __FILE__ << "\t" << "line: " << __LINE__ << "\n"
                          << "\taxis: " << axis << std::endl
                          << "\tperp: " << perp << std::endl;
        }
        else {
            const vec3 p = Plane3(s, axis).projection(s + perp);
            perp = p - s;
            perp.normalize();
            if (has_nan(perp))
                std::cerr << "file: " << __FILE__ << "\t" << "line: " << __LINE__ << "\n"
                          << "\ts:    " << s << std::endl
                          << "\taxis: " << axis << std::endl
                          << "\tperp: " << perp << std::endl;
        }

        const vec3 p = s + perp * r;
        const double angle_interval = 2.0 * M_PI / slices;

        // Create the vertices of this circular cross-section.
        CrossSection cross_section;
        for (int slice = 0; slice < slices; ++slice) {
            const double angle = slice * angle_interval;
            const vec3 a = s + mat4::rotation(axis, static_cast<float>(angle)) * (p - s);
            SurfaceMesh::Vertex v = mesh->add_vertex(a);
            cross_section.push_back(v);
        }
        crosssections.push_back(cross_section);
    }

    if (crosssections.size() < 2)
        return;

    // Stitch consecutive cross-sections together with a quad strip.
    for (std::size_t nx = 0; nx < crosssections.size() - 1; ++nx) {
        const CrossSection& current = crosssections[nx];
        const CrossSection& next = crosssections[nx + 1];
        for (std::size_t ny = 0; ny < current.size(); ++ny) {
            mesh->add_triangle(current[ny], current[(ny + 1) % current.size()], next[ny]);
            mesh->add_triangle(next[ny], current[(ny + 1) % current.size()],
                               next[(ny + 1) % next.size()]);
        }
    }
}


bool Skeleton::reconstruct_leaves(SurfaceMesh* mesh)
{
    if (!add_leaves())
        return false;

    if (generated_leaves_.empty())
        return false;

    // Each leaf is drawn as a quad (two triangles) centered at its position.
    for (std::size_t i = 0; i < generated_leaves_.size(); ++i) {
        const Leaf& leaf = generated_leaves_[i];

        // Compute the center and the major/minor axes of the leaf quad.
        const vec3 center(leaf.cPos + (0.5 * leaf.cDir * leaf.nRad));
        const vec3 major(0.5 * leaf.cDir * leaf.nLength);
        const vec3 minor(0.5 * cross(leaf.cDir, leaf.cNormal) * leaf.nRad);

        // Compute the four corners.
        const vec3 a = center - major - minor;
        const vec3 b = center + major - minor;
        const vec3 c = center + major + minor;
        const vec3 d = center - major + minor;

        SurfaceMesh::Vertex va = mesh->add_vertex(a);
        SurfaceMesh::Vertex vb = mesh->add_vertex(b);
        SurfaceMesh::Vertex vc = mesh->add_vertex(c);
        SurfaceMesh::Vertex vd = mesh->add_vertex(d);
        mesh->add_triangle(va, vb, vc);
        mesh->add_triangle(va, vc, vd);
    }

    return true;
}


bool Skeleton::extract_branch_surfaces(SurfaceMesh* result)
{
    const std::vector<Branch>& branches = get_branches_parameters();
    if (branches.empty())
        return false;

    // The number of vertices around each branch cross-section.
    static const int slices = 10;
    for (const auto& branch : branches)
        add_generalized_cylinder_to_model(result, branch, slices);

    // Remove isolated vertices (left behind when a branch was skipped).
    // Note: deleting while iterating is intentional and preserved.
    for (auto v : result->vertices()) {
        if (result->is_isolated(v))
            result->delete_vertex(v);
    }
    result->garbage_collection();

    return true;
}
