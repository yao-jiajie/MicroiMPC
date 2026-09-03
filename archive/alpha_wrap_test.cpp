#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/IO/read_points.h>
#include <CGAL/Polygon_mesh_processing/orientation.h>
#include <CGAL/Polygon_mesh_processing/self_intersections.h>
#include <CGAL/Side_of_triangle_mesh.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/alpha_wrap_3.h>
#include <CGAL/boost/graph/IO/polygon_mesh_io.h>
#include <CGAL/boost/graph/iterator.h>
#include <CGAL/boost/graph/helpers.h>
#include <CGAL/number_utils.h>
#include <CGAL/squared_distance_3.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace PMP = CGAL::Polygon_mesh_processing;

using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
using Point3 = Kernel::Point_3;
using Vector3 = Kernel::Vector_3;
using SurfaceMesh = CGAL::Surface_mesh<Point3>;

struct Options
{
  struct Probe
  {
    Point3 point;
    bool expected_inside = false;
  };

  std::string input_path;
  std::string output_off_path;
  double alpha = 0.0;
  double offset = 0.0;
  double alpha_ratio = 20.0;
  double offset_ratio = 100.0;
  bool use_absolute = false;
  std::vector<Probe> probes;
};

struct Validation
{
  bool triangle_mesh = false;
  bool closed = false;
  bool self_intersects = true;
  bool outward_oriented = false;
  bool bounds_volume = false;
  std::size_t bounded = 0;
  std::size_t boundary = 0;
  std::size_t unbounded = 0;
};

static void printUsage(const char *program)
{
  std::cerr
      << "Usage: " << program << " INPUT.{xyz,ply,off} OUTPUT.off [parameters]\n"
      << "Absolute mode: --alpha VALUE --offset VALUE\n"
      << "Relative mode: --alpha-ratio VALUE --offset-ratio VALUE\n";
}

static bool parsePositiveDouble(const std::string &text, double &value)
{
  try
  {
    std::size_t parsed = 0;
    value = std::stod(text, &parsed);
    return parsed == text.size() && std::isfinite(value) && value > 0.0;
  }
  catch (const std::exception &)
  {
    return false;
  }
}

static bool parseFiniteDouble(const std::string &text, double &value)
{
  try
  {
    std::size_t parsed = 0;
    value = std::stod(text, &parsed);
    return parsed == text.size() && std::isfinite(value);
  }
  catch (const std::exception &)
  {
    return false;
  }
}

static bool parseOptions(int argc, char **argv, Options &options)
{
  if (argc < 3)
  {
    printUsage(argv[0]);
    return false;
  }

  options.input_path = argv[1];
  options.output_off_path = argv[2];
  bool has_alpha = false;
  bool has_offset = false;
  bool has_alpha_ratio = false;
  bool has_offset_ratio = false;

  for (int i = 3; i < argc; ++i)
  {
    const std::string option = argv[i];
    if (option == "--probe")
    {
      if (i + 4 >= argc)
      {
        std::cerr << "--probe requires X Y Z inside|outside\n";
        return false;
      }
      double x = 0.0;
      double y = 0.0;
      double z = 0.0;
      if (!parseFiniteDouble(argv[++i], x) ||
          !parseFiniteDouble(argv[++i], y) ||
          !parseFiniteDouble(argv[++i], z))
      {
        std::cerr << "--probe coordinates must be finite numbers\n";
        return false;
      }
      const std::string expected = argv[++i];
      if (expected != "inside" && expected != "outside")
      {
        std::cerr << "--probe expectation must be inside or outside\n";
        return false;
      }
      options.probes.push_back(
          {Point3(x, y, z), expected == "inside"});
      continue;
    }
    if (i + 1 >= argc)
    {
      std::cerr << "Missing value for " << option << "\n";
      return false;
    }

    double value = 0.0;
    if (!parsePositiveDouble(argv[++i], value))
    {
      std::cerr << "Expected a finite positive value after " << option << "\n";
      return false;
    }

    if (option == "--alpha")
    {
      options.alpha = value;
      has_alpha = true;
    }
    else if (option == "--offset")
    {
      options.offset = value;
      has_offset = true;
    }
    else if (option == "--alpha-ratio")
    {
      options.alpha_ratio = value;
      has_alpha_ratio = true;
    }
    else if (option == "--offset-ratio")
    {
      options.offset_ratio = value;
      has_offset_ratio = true;
    }
    else
    {
      std::cerr << "Unknown option: " << option << "\n";
      return false;
    }
  }

  const bool any_absolute = has_alpha || has_offset;
  const bool any_relative = has_alpha_ratio || has_offset_ratio;
  if (any_absolute && any_relative)
  {
    std::cerr << "Absolute and relative parameter modes cannot be mixed.\n";
    return false;
  }
  if (any_absolute && !(has_alpha && has_offset))
  {
    std::cerr << "Absolute mode requires both --alpha and --offset.\n";
    return false;
  }

  options.use_absolute = any_absolute;
  return true;
}

static bool validateProbes(const SurfaceMesh &mesh,
                           const std::vector<Options::Probe> &probes)
{
  if (probes.empty())
    return true;
  CGAL::Side_of_triangle_mesh<SurfaceMesh, Kernel> side(mesh);
  bool passed = true;
  for (std::size_t index = 0; index < probes.size(); ++index)
  {
    const CGAL::Bounded_side result = side(probes[index].point);
    const bool inside =
        result == CGAL::ON_BOUNDED_SIDE || result == CGAL::ON_BOUNDARY;
    const bool matches = inside == probes[index].expected_inside;
    std::cout << "Probe[" << index << "]: "
              << (result == CGAL::ON_BOUNDED_SIDE
                      ? "inside"
                      : (result == CGAL::ON_BOUNDARY ? "boundary"
                                                     : "outside"))
              << " expected="
              << (probes[index].expected_inside ? "inside" : "outside")
              << " pass=" << (matches ? "yes" : "no") << "\n";
    passed &= matches;
  }
  return passed;
}

static std::string pathWithoutExtension(const std::string &path)
{
  const std::size_t slash = path.find_last_of("/\\");
  const std::size_t dot = path.find_last_of('.');
  if (dot == std::string::npos || (slash != std::string::npos && dot < slash))
    return path;
  return path.substr(0, dot);
}

// CGAL 5.5+ only requires alpha and offset to be strictly positive; it does
// not require offset < alpha. The latter is usually a useful operating regime,
// so main() emits a warning when it is not satisfied.
bool generateAlphaWrap(const std::vector<Point3> &points,
                       double alpha,
                       double offset,
                       SurfaceMesh &output_mesh)
{
  if (points.empty() || !std::isfinite(alpha) || !std::isfinite(offset) ||
      alpha <= 0.0 || offset <= 0.0)
    return false;

  output_mesh.clear();
  CGAL::alpha_wrap_3(points, alpha, offset, output_mesh);

  if (output_mesh.is_empty() || !CGAL::is_triangle_mesh(output_mesh) ||
      !CGAL::is_closed(output_mesh))
    return false;

  if (PMP::does_self_intersect(output_mesh))
    return false;

  // Normalize every connected component to an outward orientation before
  // normals and half-space leaves are exported.
  PMP::orient_to_bound_a_volume(
      output_mesh, CGAL::parameters::outward_orientation(true));

  return PMP::does_bound_a_volume(output_mesh) &&
         PMP::is_outward_oriented(output_mesh);
}

static Validation validateMeshAndContainment(const SurfaceMesh &mesh,
                                             const std::vector<Point3> &points)
{
  Validation validation;
  validation.triangle_mesh = CGAL::is_triangle_mesh(mesh);
  validation.closed = CGAL::is_closed(mesh);
  if (!mesh.is_empty() && validation.triangle_mesh)
    validation.self_intersects = PMP::does_self_intersect(mesh);

  if (validation.closed && validation.triangle_mesh &&
      !validation.self_intersects)
  {
    validation.bounds_volume = PMP::does_bound_a_volume(mesh);
    validation.outward_oriented = PMP::is_outward_oriented(mesh);

    // This classifies only the supplied discrete samples. Passing this check
    // does not prove containment of an unknown surface between those samples.
    CGAL::Side_of_triangle_mesh<SurfaceMesh, Kernel> side(mesh);
    std::size_t printed_outside = 0;
    for (std::size_t i = 0; i < points.size(); ++i)
    {
      const CGAL::Bounded_side result = side(points[i]);
      if (result == CGAL::ON_BOUNDED_SIDE)
      {
        ++validation.bounded;
      }
      else if (result == CGAL::ON_BOUNDARY)
      {
        ++validation.boundary;
      }
      else
      {
        ++validation.unbounded;
        if (printed_outside < 10)
        {
          std::cerr << "Outside point[" << i << "] = ["
                    << CGAL::to_double(points[i].x()) << ", "
                    << CGAL::to_double(points[i].y()) << ", "
                    << CGAL::to_double(points[i].z()) << "]\n";
          ++printed_outside;
        }
      }
    }
  }
  return validation;
}

static std::vector<std::size_t> faceVertexIds(
    const SurfaceMesh &mesh,
    SurfaceMesh::Face_index face,
    const std::map<SurfaceMesh::Vertex_index, std::size_t> &vertex_ids)
{
  std::vector<std::size_t> result;
  for (const SurfaceMesh::Vertex_index vertex :
       CGAL::vertices_around_face(mesh.halfedge(face), mesh))
    result.push_back(vertex_ids.at(vertex));
  return result;
}

static std::vector<std::size_t> adjacentFaceIds(
    const SurfaceMesh &mesh,
    SurfaceMesh::Face_index face,
    const std::map<SurfaceMesh::Face_index, std::size_t> &face_ids)
{
  std::set<std::size_t> neighbors;
  for (const SurfaceMesh::Halfedge_index halfedge :
       CGAL::halfedges_around_face(mesh.halfedge(face), mesh))
  {
    const SurfaceMesh::Face_index neighbor =
        mesh.face(mesh.opposite(halfedge));
    if (neighbor != SurfaceMesh::null_face())
      neighbors.insert(face_ids.at(neighbor));
  }
  return std::vector<std::size_t>(neighbors.begin(), neighbors.end());
}

static bool writeGeometryJson(const std::string &path,
                              const SurfaceMesh &mesh,
                              double alpha,
                              double offset,
                              const Validation &validation)
{
  std::ofstream out(path);
  if (!out)
    return false;
  out << std::setprecision(17);

  std::map<SurfaceMesh::Vertex_index, std::size_t> vertex_ids;
  std::map<SurfaceMesh::Face_index, std::size_t> face_ids;
  std::size_t id = 0;
  for (const SurfaceMesh::Vertex_index vertex : mesh.vertices())
    vertex_ids[vertex] = id++;
  id = 0;
  for (const SurfaceMesh::Face_index face : mesh.faces())
    face_ids[face] = id++;

  out << "{\n"
      << "  \"metadata\": {\n"
      << "    \"alpha\": " << alpha << ",\n"
      << "    \"offset\": " << offset << ",\n"
      << "    \"halfspace_convention\": \"psi_i(x) = n_i^T (x - w_i) = n_i^T x + d_i\",\n"
      << "    \"validation\": {\"closed\": "
      << (validation.closed ? "true" : "false")
      << ", \"triangle_mesh\": "
      << (validation.triangle_mesh ? "true" : "false")
      << ", \"self_intersects\": "
      << (validation.self_intersects ? "true" : "false")
      << ", \"outward_oriented\": "
      << (validation.outward_oriented ? "true" : "false")
      << ", \"bounded_points\": " << validation.bounded
      << ", \"boundary_points\": " << validation.boundary
      << ", \"unbounded_points\": " << validation.unbounded << "}\n"
      << "  },\n";

  out << "  \"vertices\": [\n";
  std::size_t vertex_counter = 0;
  for (const SurfaceMesh::Vertex_index vertex : mesh.vertices())
  {
    const Point3 &point = mesh.point(vertex);
    out << "    {\"id\": " << vertex_ids.at(vertex)
        << ", \"position\": [" << CGAL::to_double(point.x()) << ", "
        << CGAL::to_double(point.y()) << ", "
        << CGAL::to_double(point.z()) << "]}";
    out << (++vertex_counter == mesh.number_of_vertices() ? "\n" : ",\n");
  }
  out << "  ],\n";

  out << "  \"edges\": [\n";
  std::size_t edge_counter = 0;
  for (const SurfaceMesh::Edge_index edge : mesh.edges())
  {
    const SurfaceMesh::Halfedge_index halfedge = mesh.halfedge(edge);
    const SurfaceMesh::Vertex_index source = mesh.source(halfedge);
    const SurfaceMesh::Vertex_index target = mesh.target(halfedge);
    const SurfaceMesh::Face_index face0 = mesh.face(halfedge);
    const SurfaceMesh::Face_index face1 = mesh.face(mesh.opposite(halfedge));
    const double length =
        std::sqrt(CGAL::to_double(CGAL::squared_distance(
            mesh.point(source), mesh.point(target))));

    out << "    {\"id\": " << edge_counter
        << ", \"vertices\": [" << vertex_ids.at(source) << ", "
        << vertex_ids.at(target) << "], \"adjacent_faces\": [";
    if (face0 != SurfaceMesh::null_face())
      out << face_ids.at(face0);
    else
      out << -1;
    out << ", ";
    if (face1 != SurfaceMesh::null_face())
      out << face_ids.at(face1);
    else
      out << -1;
    out << "], \"length\": " << length << "}";
    out << (++edge_counter == mesh.number_of_edges() ? "\n" : ",\n");
  }
  out << "  ],\n";

  out << "  \"faces\": [\n";
  std::size_t face_counter = 0;
  bool normals_are_unit = true;
  for (const SurfaceMesh::Face_index face : mesh.faces())
  {
    const std::vector<std::size_t> vertices =
        faceVertexIds(mesh, face, vertex_ids);
    if (vertices.size() != 3)
      return false;

    std::vector<Point3> points;
    for (const SurfaceMesh::Vertex_index vertex :
         CGAL::vertices_around_face(mesh.halfedge(face), mesh))
      points.push_back(mesh.point(vertex));

    const Vector3 cross =
        CGAL::cross_product(points[1] - points[0], points[2] - points[0]);
    const double norm = std::sqrt(CGAL::to_double(cross.squared_length()));
    if (!std::isfinite(norm) || norm <= std::numeric_limits<double>::epsilon())
      return false;
    const double nx = CGAL::to_double(cross.x()) / norm;
    const double ny = CGAL::to_double(cross.y()) / norm;
    const double nz = CGAL::to_double(cross.z()) / norm;
    const double unit_norm = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (std::abs(unit_norm - 1.0) > 1e-9)
      normals_are_unit = false;

    const double wx = CGAL::to_double(points[0].x());
    const double wy = CGAL::to_double(points[0].y());
    const double wz = CGAL::to_double(points[0].z());
    const double plane_offset = -(nx * wx + ny * wy + nz * wz);
    const std::vector<std::size_t> neighbors =
        adjacentFaceIds(mesh, face, face_ids);

    out << "    {\"id\": " << face_ids.at(face)
        << ", \"vertices\": [" << vertices[0] << ", " << vertices[1]
        << ", " << vertices[2] << "], \"normal\": ["
        << nx << ", " << ny << ", " << nz << "], \"point\": ["
        << wx << ", " << wy << ", " << wz << "], \"offset\": "
        << plane_offset << ", \"adjacent_faces\": [";
    for (std::size_t i = 0; i < neighbors.size(); ++i)
    {
      if (i != 0)
        out << ", ";
      out << neighbors[i];
    }
    out << "]}";
    out << (++face_counter == mesh.number_of_faces() ? "\n" : ",\n");
  }
  out << "  ]\n}\n";
  return static_cast<bool>(out) && normals_are_unit;
}

int main(int argc, char **argv)
{
  Options options;
  if (!parseOptions(argc, argv, options))
    return EXIT_FAILURE;

  std::vector<Point3> points;
  if (!CGAL::IO::read_points(options.input_path, std::back_inserter(points)) ||
      points.empty())
  {
    std::cerr << "Failed to read a non-empty XYZ/PLY/OFF point set: "
              << options.input_path << "\n";
    return EXIT_FAILURE;
  }

  double xmin = std::numeric_limits<double>::infinity();
  double ymin = std::numeric_limits<double>::infinity();
  double zmin = std::numeric_limits<double>::infinity();
  double xmax = -std::numeric_limits<double>::infinity();
  double ymax = -std::numeric_limits<double>::infinity();
  double zmax = -std::numeric_limits<double>::infinity();
  for (const Point3 &point : points)
  {
    const double x = CGAL::to_double(point.x());
    const double y = CGAL::to_double(point.y());
    const double z = CGAL::to_double(point.z());
    xmin = std::min(xmin, x);
    ymin = std::min(ymin, y);
    zmin = std::min(zmin, z);
    xmax = std::max(xmax, x);
    ymax = std::max(ymax, y);
    zmax = std::max(zmax, z);
  }
  const double dx = xmax - xmin;
  const double dy = ymax - ymin;
  const double dz = zmax - zmin;
  const double bbox_diagonal = std::sqrt(dx * dx + dy * dy + dz * dz);
  if (!std::isfinite(bbox_diagonal) || bbox_diagonal <= 0.0)
  {
    std::cerr << "The point-set bounding box must have a positive diagonal.\n";
    return EXIT_FAILURE;
  }

  if (!options.use_absolute)
  {
    options.alpha = bbox_diagonal / options.alpha_ratio;
    options.offset = bbox_diagonal / options.offset_ratio;
  }
  if (options.offset >= options.alpha)
  {
    std::cerr << "Warning: offset >= alpha. CGAL permits this, but a small "
                 "fraction of alpha is normally recommended.\n";
  }

  std::cout << std::setprecision(17)
            << "点云数量: " << points.size() << "\n"
            << "包围盒范围: [" << xmin << ", " << ymin << ", " << zmin
            << "] - [" << xmax << ", " << ymax << ", " << zmax << "]\n"
            << "包围盒对角线: " << bbox_diagonal << "\n"
            << "alpha: " << options.alpha << "\n"
            << "offset: " << options.offset << "\n";

  SurfaceMesh mesh;
  const auto start = std::chrono::steady_clock::now();
  const bool generated =
      generateAlphaWrap(points, options.alpha, options.offset, mesh);
  const double runtime_ms =
      std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - start)
          .count();
  if (!generated)
  {
    std::cerr << "Alpha wrapping failed output validity checks.\n";
    return EXIT_FAILURE;
  }

  const Validation validation = validateMeshAndContainment(mesh, points);
  const bool probes_passed = validateProbes(mesh, options.probes);
  const std::string output_base = pathWithoutExtension(options.output_off_path);
  const std::string output_ply_path = output_base + ".ply";
  const std::string output_json_path = output_base + "_geometry.json";

  const bool wrote_off = CGAL::IO::write_polygon_mesh(
      options.output_off_path, mesh, CGAL::parameters::stream_precision(17));
  const bool wrote_ply = CGAL::IO::write_polygon_mesh(
      output_ply_path, mesh, CGAL::parameters::stream_precision(17));
  const bool wrote_json = writeGeometryJson(
      output_json_path, mesh, options.alpha, options.offset, validation);

  std::cout << "输出顶点数: " << mesh.number_of_vertices() << "\n"
            << "输出边数: " << mesh.number_of_edges() << "\n"
            << "输出面数: " << mesh.number_of_faces() << "\n"
            << "是否闭合: " << (validation.closed ? "是" : "否") << "\n"
            << "是否三角网格: " << (validation.triangle_mesh ? "是" : "否")
            << "\n"
            << "是否自交: " << (validation.self_intersects ? "是" : "否")
            << "\n"
            << "是否方向一致且朝外: "
            << ((validation.outward_oriented && validation.bounds_volume)
                    ? "是"
                    : "否")
            << "\n"
            << "ON_BOUNDED_SIDE: " << validation.bounded << "\n"
            << "ON_BOUNDARY: " << validation.boundary << "\n"
            << "ON_UNBOUNDED_SIDE: " << validation.unbounded << "\n"
            << "运行时间(ms): " << runtime_ms << "\n"
            << "METRICS alpha=" << options.alpha
            << " offset=" << options.offset
            << " vertices=" << mesh.number_of_vertices()
            << " edges=" << mesh.number_of_edges()
            << " faces=" << mesh.number_of_faces()
            << " runtime_ms=" << runtime_ms
            << " outside_points=" << validation.unbounded
            << " closed=" << (validation.closed ? 1 : 0)
            << " triangle=" << (validation.triangle_mesh ? 1 : 0)
            << " self_intersect=" << (validation.self_intersects ? 1 : 0)
            << " oriented="
            << ((validation.outward_oriented && validation.bounds_volume) ? 1
                                                                          : 0)
            << "\n";

  const bool valid =
      validation.closed && validation.triangle_mesh &&
      !validation.self_intersects && validation.outward_oriented &&
      validation.bounds_volume && validation.unbounded == 0;
  const bool all_valid = valid && probes_passed;
  if (!wrote_off || !wrote_ply || !wrote_json)
    std::cerr << "Failed to write one or more requested output files.\n";
  if (validation.unbounded != 0)
    std::cerr << "Containment acceptance failed: input points lie outside.\n";

  return (all_valid && wrote_off && wrote_ply && wrote_json) ? EXIT_SUCCESS
                                                             : EXIT_FAILURE;
}
