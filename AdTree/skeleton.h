#ifndef ADTREE_SKELETON_H
#define ADTREE_SKELETON_H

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

#include <boost/graph/adjacency_list.hpp>
#include <boost/graph/dijkstra_shortest_paths.hpp>

#include <3rd_party/kd_tree/Vector3D.h>
#include <3rd_party/kd_tree/KdTree.h>
#include <easy3d/core/types.h>

namespace easy3d {
    class PointCloud;
    class SurfaceMesh;
}

//----------------------------------------------------------------------------
// Graph types used by the reconstruction pipeline.
//
// The skeleton is represented as an undirected boost graph. Vertex and edge
// attributes are stored directly on the graph elements (see the property
// structs below), which avoids maintaining parallel data structures.
//----------------------------------------------------------------------------

// Attributes attached to every vertex of the skeleton graphs.
struct SGraphVertexProp
{
    easy3d::vec3      cVert;            // 3D position of the vertex
    std::size_t       nParent;          // index of the parent vertex (root points to itself)
    double            lengthOfSubtree;  // accumulated/representative length below this vertex

    double            radius;           // radius of the smoothed skeleton vertex
    bool              visited;          // traversal flag used while extracting branches
};

// Attributes attached to every edge of the skeleton graphs.
struct SGraphEdgeProp
{
    double              nWeight;    // edge weight (branch thickness/length measure)
    double              nRadius;    // fitted branch radius
    std::vector<int>    vecPoints;  // indices of the cloud points assigned to this edge
};

// Undirected graph with the vertex and edge properties defined above.
// NOTE: this `Graph` type is local to AdTree and is unrelated to
//       easy3d::Graph, which is only used for exporting the skeleton.
typedef boost::adjacency_list<boost::setS, boost::vecS, boost::undirectedS,
                              SGraphVertexProp, SGraphEdgeProp> Graph;
typedef boost::graph_traits<Graph>::vertex_descriptor SGraphVertexDescriptor;
typedef boost::graph_traits<Graph>::edge_descriptor   SGraphEdgeDescriptor;
typedef boost::graph_traits<Graph>::vertex_iterator   SGraphVertexIterator;
typedef boost::graph_traits<Graph>::edge_iterator     SGraphEdgeIterator;
typedef boost::graph_traits<Graph>::adjacency_iterator SGraphAdjacencyIterator;
typedef boost::graph_traits<Graph>::out_edge_iterator SGraphOutEdgeIterator;

// A randomly generated leaf (a small quad in the final surface model).
struct Leaf
{
    easy3d::vec3 cPos;      // leaf center
    easy3d::vec3 cNormal;   // leaf orientation (normal of the quad)
    easy3d::vec3 cDir;      // direction in which the leaf points
    double       nRad;      // half width of the leaf
    double       nLength;   // length of the leaf
    SGraphVertexDescriptor pSource; // skeleton vertex the leaf grows from
};

// A path through the skeleton graph, used by the branch smoothing step.
typedef std::vector<SGraphVertexDescriptor> Path;

/**
 * Reconstructs a tree skeleton and a branch surface from a single-tree point
 * cloud. The pipeline follows the AdTree paper:
 *
 *   1. build a Delaunay (tetrahedral) graph over the points     (build_delaunay)
 *   2. extract the minimum spanning tree                        (extract_mst)
 *   3. simplify the tree graph                                  (simplify_skeleton)
 *   4. estimate branch radii and fit the trunk                  (compute_branch_radius)
 *   5. smooth the skeleton                                      (smooth_skeleton)
 *   6. generate generalized cylinders for the branches          (extract_branch_surfaces)
 *
 * Leaves can optionally be generated afterwards (reconstruct_leaves).
 */
class Skeleton
{
public:
    Skeleton();
    ~Skeleton();

    // Reconstruct the branch surface (`result`) from `cloud`.
    bool reconstruct_branches(const easy3d::PointCloud* cloud, easy3d::SurfaceMesh* result);
    // Add randomly generated leaves to `result` (requires reconstruct_branches).
    bool reconstruct_leaves(easy3d::SurfaceMesh* result);

    /*-------------------------------------------------------------*/
    /*------------ Retrieve the intermediate results --------------*/
    /*-------------------------------------------------------------*/
    const Graph& get_delaunay() const { return delaunay_; }
    const Graph& get_mst() const { return mst_; }
    const Graph& get_simplified_skeleton() const { return simplified_skeleton_; }
    const Graph& get_smoothed_skeleton() const { return smoothed_skeleton_; }

    // A single branch of the smoothed skeleton, stored as a polyline with one
    // radius per point.
    struct Branch {
        std::vector<easy3d::vec3> points;
        std::vector<double>       radii;
    };
    std::vector<Branch> get_branches_parameters() const;

private:
    /*-------------------------------------------------------------*/
    /*--------------------- Pipeline methods ----------------------*/
    /*-------------------------------------------------------------*/
    // Build the initial Delaunay graph from the input point cloud.
    bool build_delaunay(const easy3d::PointCloud* cloud);

    // Extract the minimum spanning tree from the Delaunay graph.
    bool extract_mst();

    // Simplify the MST by removing unimportant and collapsed edges.
    bool simplify_skeleton();

    // Estimate the branch radii and fit the trunk.
    bool compute_branch_radius();

    // Replace the polyline skeleton by smooth (Hermite) curves.
    bool smooth_skeleton();

    // Extract the branch surfaces as generalized cylinders.
    bool extract_branch_surfaces(easy3d::SurfaceMesh* result);

    // Add random leaves at all skeleton end vertices.
    bool add_leaves();

    /*-------------------------------------------------------------*/
    /*------ Methods for skeleton refining/simplification ---------*/
    /*-------------------------------------------------------------*/
    // Eliminate unimportant small edges and keep the main skeleton.
    void keep_main_skeleton(Graph* i_Graph, double subtree_Threshold);

    // Remove similar or collapsed edges in an iterative fashion.
    void merge_collapsed_edges();

    // Check whether two children of `i_dVertex` overlap and can be merged.
    bool check_overlap_child_vertex(Graph* i_Graph, SGraphVertexDescriptor i_dVertex);

    // Check whether `i_dVertex` lies almost on the line through its parent and
    // its only child, in which case the vertex is removed.
    bool check_single_child_vertex(Graph* i_Graph, SGraphVertexDescriptor i_dVertex);

    // Merge the source vertex into the target vertex.
    bool merge_vertices(Graph* i_Graph, SGraphVertexDescriptor i_dSource,
                        SGraphVertexDescriptor i_dTarget, double i_wSource,
                        double i_wTarget);

    /*-------------------------------------------------------------*/
    /*---------- Methods for graph attribute computation ----------*/
    /*-------------------------------------------------------------*/
    // Compute the weights of the edges in the Delaunay graph.
    void compute_delaunay_weight();

    // Find and assign the root vertex in the input graph.
    void compute_root_vertex(Graph* i_Graph);

    // Compute the length of the subtree of each vertex (recursive).
    void compute_length_of_subtree(Graph* i_Graph, SGraphVertexDescriptor i_dVertex);

    // Compute edge weights from the subtree lengths of the end vertices.
    void compute_graph_edges_weight(Graph* i_Graph);

    // Compute the radius of the remaining edges from the edge weights.
    void compute_all_edges_radius(double trunkRadius);

    // Compute the merge value between a source and a target vertex.
    double compute_merge_value(Graph* i_Graph, SGraphVertexDescriptor i_dSource,
                               SGraphVertexDescriptor i_dTarget);

    /*-------------------------------------------------------------*/
    /*-------------- Methods for point cloud processing -----------*/
    /*-------------------------------------------------------------*/
    // Identify and centralize main-branch points according to the density.
    std::vector<Vector3D> centralize_main_points(easy3d::PointCloud* cloud);

    // Estimate the initial trunk radius from the raw points.
    void obtain_initial_radius(easy3d::PointCloud* cloud);

    /*-------------------------------------------------------------*/
    /*------------------ Methods for branch fitting ---------------*/
    /*-------------------------------------------------------------*/
    // Assign the cloud points to the branch edges.
    void assign_points_to_edges();

    // Fit an accurate cylinder to the trunk.
    void fit_trunk();

    /*-------------------------------------------------------------*/
    /*------------------ Methods for adding leaves ----------------*/
    /*-------------------------------------------------------------*/
    // Find the end vertices of the skeleton graph.
    std::vector<SGraphVertexDescriptor> find_end_vertices();

    // Generate random leaves for one leaf vertex.
    void generate_leaves(SGraphVertexDescriptor i_LeafVertex, double leafsize_Factor);

    /*-------------------------------------------------------------*/
    /*------------ Methods for getting branch paths ---------------*/
    /*-------------------------------------------------------------*/
    // Split the skeleton into paths that can be smoothed independently.
    void get_graph_for_smooth(std::vector<Path>& pathList);

    /*-------------------------------------------------------------*/
    /*------------ Methods for surface extraction -----------------*/
    /*-------------------------------------------------------------*/
    // Mesh a generalized cylinder into a surface mesh.
    void add_generalized_cylinder_to_model(easy3d::SurfaceMesh* mesh,
                                           const Branch& branch, int slices);

private:
    /* Raw point cloud data and its kd-tree. */
    Vector3D* cloud_points_;
    KdTree*   kd_tree_;

    /* Initial and refined skeletons. */
    Graph delaunay_;
    Graph mst_;
    Graph simplified_skeleton_;
    Graph smoothed_skeleton_;

    /* Generated leaves. */
    std::vector<Leaf> generated_leaves_;

    /* Important vertices and geometric attributes. */
    SGraphVertexDescriptor root_vertex_;
    Vector3D               root_position_;
    double                 trunk_radius_;
    double                 tree_height_;
    double                 bounding_distance_;

    bool quiet_;
};

#endif
