/*
 * Copyright 2010 SRI International
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef KARTO_SDK__MAPPER_H_
#define KARTO_SDK__MAPPER_H_

#include <map>
#include <vector>
#include <unordered_map>
#include <queue>
#include <algorithm>
#include <chrono>
#include <limits>
#include <utility>
#include <string>

#include "tbb/parallel_for_each.h"
#include "tbb/parallel_for.h"
#include "tbb/blocked_range.h"

#include "Eigen/Core"
#include "rclcpp/rclcpp.hpp"
#include "Karto.h"  // NOLINT
#include "nanoflann_adaptors.h"  // NOLINT
#include <boost/serialization/version.hpp>  // NOLINT


namespace karto
{
////////////////////////////////////////////////////////////////////////////////////////
// Listener classes

/**
 * Abstract class to listen to mapper general messages
 */
class MapperListener
{
public:
  /**
   * Called with general message
   */
  virtual void Info(const std::string & /*rInfo*/) {}
  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
  }
};
BOOST_SERIALIZATION_ASSUME_ABSTRACT(MapperListener)
/**
 * Abstract class to listen to mapper debug messages
 */
class MapperDebugListener
{
public:
  /**
   * Called with debug message
   */
  virtual void Debug(const std::string & /*rInfo*/) {}
  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
  }
};
BOOST_SERIALIZATION_ASSUME_ABSTRACT(MapperDebugListener)
/**
 * Abstract class to listen to mapper loop closure messages
 */
class MapperLoopClosureListener : public MapperListener
{
public:
  /**
   * Called when checking for loop closures
   */
  virtual void LoopClosureCheck(const std::string & /*rInfo*/) {}

  /**
   * Called when loop closure is starting
   */
  virtual void BeginLoopClosure(const std::string & /*rInfo*/) {}

  /**
   * Called when loop closure is over
   */
  virtual void EndLoopClosure(const std::string & /*rInfo*/) {}
  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
  }
};    // MapperLoopClosureListener
BOOST_SERIALIZATION_ASSUME_ABSTRACT(MapperLoopClosureListener)
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

/**
 * Class for edge labels
 */
class EdgeLabel
{
public:
  /**
   * Default constructor
   */
  EdgeLabel()
  {
  }

  /**
   * Destructor
   */
  virtual ~EdgeLabel()
  {
  }
  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
  }
};    // EdgeLabel

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

// A LinkInfo object contains the requisite information for the "spring"
// that links two scans together--the pose difference and the uncertainty
// (represented by a covariance matrix).
class LinkInfo : public EdgeLabel
{
public:
  /**
   * Constructs a link between the given poses
   * @param rPose1
   * @param rPose2
   * @param rCovariance
   */
  LinkInfo()
  {
  }
  LinkInfo(const Pose2 & rPose1, const Pose2 & rPose2, const Matrix3 & rCovariance)
  {
    Update(rPose1, rPose2, rCovariance);
  }

  /**
   * Destructor
   */
  virtual ~LinkInfo()
  {
  }

public:
  /**
   * Changes the link information to be the given parameters
   * @param rPose1
   * @param rPose2
   * @param rCovariance
   */
  void Update(const Pose2 & rPose1, const Pose2 & rPose2, const Matrix3 & rCovariance)
  {
    m_Pose1 = rPose1;
    m_Pose2 = rPose2;

    // transform second pose into the coordinate system of the first pose
    Transform transform(rPose1, Pose2());
    m_PoseDifference = transform.TransformPose(rPose2);

    // transform covariance into reference of first pose
    Matrix3 rotationMatrix;
    rotationMatrix.FromAxisAngle(0, 0, 1, -rPose1.GetHeading());

    m_Covariance = rotationMatrix * rCovariance * rotationMatrix.Transpose();
  }

  /**
   * Gets the first pose
   * @return first pose
   */
  inline const Pose2 & GetPose1()
  {
    return m_Pose1;
  }

  /**
   * Gets the second pose
   * @return second pose
   */
  inline const Pose2 & GetPose2()
  {
    return m_Pose2;
  }

  /**
   * Gets the pose difference
   * @return pose difference
   */
  inline const Pose2 & GetPoseDifference()
  {
    return m_PoseDifference;
  }

  /**
   * Gets the link covariance
   * @return link covariance
   */
  inline const Matrix3 & GetCovariance()
  {
    return m_Covariance;
  }

  /**
   * Changes the link information to also record the sensor-frame (not robot-frame) relative
   * pose and covariance the measurement was actually made in. Used for online joint
   * lidar<->base_link extrinsic calibration: the robot-frame pose difference above already has
   * the (possibly wrong) sensor offset baked in and removed, so it cannot be used to re-derive
   * the offset. This keeps the raw sensor-frame measurement around instead.
   * @param rSensorPose1
   * @param rSensorPose2
   * @param rCovariance
   */
  void UpdateSensorFrame(
    const Pose2 & rSensorPose1, const Pose2 & rSensorPose2,
    const Matrix3 & rCovariance)
  {
    Transform transform(rSensorPose1, Pose2());
    m_SensorPoseDifference = transform.TransformPose(rSensorPose2);

    Matrix3 rotationMatrix;
    rotationMatrix.FromAxisAngle(0, 0, 1, -rSensorPose1.GetHeading());

    m_SensorCovariance = rotationMatrix * rCovariance * rotationMatrix.Transpose();
    m_HasSensorFrameData = true;
  }

  /**
   * Gets the sensor-frame pose difference
   * @return sensor-frame pose difference
   */
  inline const Pose2 & GetSensorPoseDifference()
  {
    return m_SensorPoseDifference;
  }

  /**
   * Gets the sensor-frame link covariance
   * @return sensor-frame link covariance
   */
  inline const Matrix3 & GetSensorCovariance()
  {
    return m_SensorCovariance;
  }

  /**
   * Whether this link was constructed with sensor-frame data (false for edges loaded from a
   * pose graph serialized before extrinsic calibration support was added)
   * @return true if sensor-frame data is present
   */
  inline kt_bool HasSensorFrameData() const
  {
    return m_HasSensorFrameData;
  }

  /**
   * Changes the link information to also record the *odometry-frame* relative pose between the
   * two scans -- i.e. the robot-frame motion as measured independently of the lidar (from
   * LocalizedRangeScan::GetOdometricPose(), which traces back to fused wheel+IMU odometry via
   * TF, not scan matching). This is what makes the lidar<->base_link extrinsic identifiable at
   * all when jointly optimized: a sensor-frame-only pose graph has an exact SE(2) conjugation
   * symmetry in the extrinsic (see PLAN.md addendum), the same reason hand-eye calibration
   * needs two independent measurement streams of the same motion (AX=XB), not one.
   * @param rOdomPose1
   * @param rOdomPose2
   */
  void UpdateOdometryFrame(const Pose2 & rOdomPose1, const Pose2 & rOdomPose2)
  {
    Transform transform(rOdomPose1, Pose2());
    m_OdomPoseDifference = transform.TransformPose(rOdomPose2);
    m_HasOdomFrameData = true;
  }

  /**
   * Gets the odometry-frame pose difference
   * @return odometry-frame pose difference
   */
  inline const Pose2 & GetOdomPoseDifference()
  {
    return m_OdomPoseDifference;
  }

  /**
   * Whether this link was constructed with odometry-frame data (false for edges loaded from a
   * pose graph serialized before this was added)
   * @return true if odometry-frame data is present
   */
  inline kt_bool HasOdomFrameData() const
  {
    return m_HasOdomFrameData;
  }

  /**
   * What created this edge (REFLECTOR_SLAM.md §5.9, diagnosis); not serialized, so edges loaded
   * with a map report kOriginUnknown.
   */
  enum Origin : kt_int32u { kOriginUnknown = 0, kOriginSequential, kOriginNearChain,
    kOriginLoopClosure };
  inline void SetOrigin(kt_int32u origin) {m_Origin = origin;}
  inline kt_int32u GetOrigin() const {return m_Origin;}

private:
  Pose2 m_Pose1;
  Pose2 m_Pose2;
  Pose2 m_PoseDifference;
  Matrix3 m_Covariance;

  Pose2 m_SensorPoseDifference;
  Matrix3 m_SensorCovariance;
  kt_bool m_HasSensorFrameData = false;

  Pose2 m_OdomPoseDifference;
  kt_bool m_HasOdomFrameData = false;
  kt_int32u m_Origin = kOriginUnknown;

  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
    ar & BOOST_SERIALIZATION_BASE_OBJECT_NVP(EdgeLabel);
    ar & BOOST_SERIALIZATION_NVP(m_Pose1);
    ar & BOOST_SERIALIZATION_NVP(m_Pose2);
    ar & BOOST_SERIALIZATION_NVP(m_PoseDifference);
    ar & BOOST_SERIALIZATION_NVP(m_Covariance);
    if (version >= 1) {
      ar & BOOST_SERIALIZATION_NVP(m_SensorPoseDifference);
      ar & BOOST_SERIALIZATION_NVP(m_SensorCovariance);
      ar & BOOST_SERIALIZATION_NVP(m_HasSensorFrameData);
    } else if (Archive::is_loading::value) {
      m_HasSensorFrameData = false;
    }
    if (version >= 2) {
      ar & BOOST_SERIALIZATION_NVP(m_OdomPoseDifference);
      ar & BOOST_SERIALIZATION_NVP(m_HasOdomFrameData);
    } else if (Archive::is_loading::value) {
      m_HasOdomFrameData = false;
    }
  }
};    // LinkInfo

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

template<typename T>
class Edge;

/**
 * Represents an object in a graph
 */
template<typename T>
class Vertex
{
  friend class Edge<T>;

public:
  /**
   * Constructs a vertex representing the given object
   * @param pObject
   */
  Vertex()
  : m_pObject(NULL), m_Score(1.0)
  {
  }

  explicit Vertex(T * pObject)
  : m_pObject(pObject), m_Score(1.0)
  {
  }

  /**
   * Destructor
   */
  virtual ~Vertex()
  {
  }

  /**
   * Gets edges adjacent to this vertex
   * @return adjacent edges
   */
  inline const std::vector<Edge<T> *> & GetEdges() const
  {
    return m_Edges;
  }

  /**
   * Removes an edge at a position
   */
  inline void RemoveEdge(const int & idx)
  {
    m_Edges[idx] = NULL;
    m_Edges.erase(m_Edges.begin() + idx);
  }

  /**
   * Gets score for vertex
   * @return score
   */
  inline const double GetScore() const
  {
    return m_Score;
  }

  /**
   * Sets score for vertex
   * @return adjacent edges
   */
  inline void SetScore(const double score)
  {
    m_Score = score;
  }

  /**
   * Gets the object associated with this vertex
   * @return the object
   */
  inline T * GetObject() const
  {
    return m_pObject;
  }

  /**
   * Deletes the object held by this vertex
   */
  inline void RemoveObject()
  {
    m_pObject = NULL;
  }

  /**
   * Gets a vector of the vertices adjacent to this vertex
   * @return adjacent vertices
   */
  std::vector<Vertex<T> *> GetAdjacentVertices() const
  {
    std::vector<Vertex<T> *> vertices;

    const_forEach(typename std::vector<Edge<T> *>, &m_Edges)
    {
      Edge<T> * pEdge = *iter;

      if (pEdge == NULL) {
        continue;
      }

      // check both source and target because we have a undirected graph
      if (pEdge->GetSource() != this) {
        vertices.push_back(pEdge->GetSource());
      }

      if (pEdge->GetTarget() != this) {
        vertices.push_back(pEdge->GetTarget());
      }
    }

    return vertices;
  }

private:
  /**
   * Adds the given edge to this vertex's edge list
   * @param pEdge edge to add
   */
  inline void AddEdge(Edge<T> * pEdge)
  {
    m_Edges.push_back(pEdge);
  }

  T * m_pObject;
  std::vector<Edge<T> *> m_Edges;
  kt_double m_Score;

  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
    ar & BOOST_SERIALIZATION_NVP(m_pObject);
    ar & BOOST_SERIALIZATION_NVP(m_Edges);
    ar & BOOST_SERIALIZATION_NVP(m_Score);
  }
};    // Vertex<T>

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

/**
 * Represents an edge in a graph
 */
template<typename T>
class Edge
{
public:
  /**
   * Constructs an edge from the source to target vertex
   * @param pSource
   * @param pTarget
   */
  Edge()
  : m_pSource(NULL),
    m_pTarget(NULL),
    m_pLabel(NULL)
  {
  }
  Edge(Vertex<T> * pSource, Vertex<T> * pTarget)
  : m_pSource(pSource),
    m_pTarget(pTarget),
    m_pLabel(NULL)
  {
    m_pSource->AddEdge(this);
    m_pTarget->AddEdge(this);
  }

  /**
   * Destructor
   */
  virtual ~Edge()
  {
    m_pSource = NULL;
    m_pTarget = NULL;

    if (m_pLabel != NULL) {
      delete m_pLabel;
      m_pLabel = NULL;
    }
  }

public:
  /**
   * Gets the source vertex
   * @return source vertex
   */
  inline Vertex<T> * GetSource() const
  {
    return m_pSource;
  }

  /**
   * Gets the target vertex
   * @return target vertex
   */
  inline Vertex<T> * GetTarget() const
  {
    return m_pTarget;
  }

  /**
   * Gets the link info
   * @return link info
   */
  inline EdgeLabel * GetLabel()
  {
    return m_pLabel;
  }

  /**
   * Sets the link payload
   * @param pLabel
   */
  inline void SetLabel(EdgeLabel * pLabel)
  {
    m_pLabel = pLabel;
  }

private:
  Vertex<T> * m_pSource;
  Vertex<T> * m_pTarget;
  EdgeLabel * m_pLabel;

  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
    ar & BOOST_SERIALIZATION_NVP(m_pSource);
    ar & BOOST_SERIALIZATION_NVP(m_pTarget);
    ar & BOOST_SERIALIZATION_NVP(m_pLabel);
  }
};    // class Edge<T>

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

/**
 * Visitor class
 */
template<typename T>
class Visitor
{
public:
  /**
   * Applies the visitor to the vertex
   * @param pVertex
   * @return true if the visitor accepted the vertex, false otherwise
   */
  virtual kt_bool Visit(Vertex<T> * pVertex) = 0;
  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
  }
};    // Visitor<T>
BOOST_SERIALIZATION_ASSUME_ABSTRACT(Visitor<LocalizedRangeScan>)
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

template<typename T>
class Graph;

/**
* Graph traversal algorithm
*/
template<typename T>
class GraphTraversal
{
public:
  GraphTraversal()
  {
  }

  explicit GraphTraversal(Graph<T> * pGraph)
  : m_pGraph(pGraph)
  {
  }

  virtual ~GraphTraversal()
  {
  }

public:
  virtual std::vector<T *> TraverseForScans(Vertex<T> * pStartVertex, Visitor<T> * pVisitor) = 0;
  virtual std::vector<Vertex<T> *> TraverseForVertices(
    Vertex<T> * pStartVertex,
    Visitor<T> * pVisitor) = 0;

protected:
  Graph<T> * m_pGraph;

  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
    ar & BOOST_SERIALIZATION_NVP(m_pGraph);
  }
};    // GraphTraversal<T>
BOOST_SERIALIZATION_ASSUME_ABSTRACT(GraphTraversal<LocalizedRangeScan>)

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

/**
 * Graph
 */
template<typename T>
class Graph
{
public:
  /**
   * Maps names to vector of vertices
   */
  typedef std::map<Name, std::map<int, Vertex<T> *>> VertexMap;

public:
  /**
   * Default constructor
   */
  Graph()
  {
  }

  /**
   * Destructor
   */
  virtual ~Graph()
  {
    Clear();
  }

public:
  /**
   * Adds and indexes the given vertex into the map using the given name
   * @param rName
   * @param pVertex
   */
  inline void AddVertex(const Name & rName, Vertex<T> * pVertex)
  {
    m_Vertices[rName].insert({pVertex->GetObject()->GetStateId(), pVertex});
  }

  /**
   * Removes a given vertex into the map using the given name
   * @param rName
   * @param pVertex
   */
  inline void RemoveVertex(const Name & rName, const int & idx)
  {
    std::map<int, Vertex<LocalizedRangeScan> *>::iterator it = m_Vertices[rName].find(idx);
    if (it != m_Vertices[rName].end()) {
      it->second = NULL;
      m_Vertices[rName].erase(it);
    } else {
      std::cout << "RemoveVertex: Failed to remove vertex " << idx <<
        " because it doesnt exist in m_Vertices." << std::endl;
    }
  }

  /**
   * Adds an edge to the graph
   * @param pEdge
   */
  inline void AddEdge(Edge<T> * pEdge)
  {
    m_Edges.push_back(pEdge);
  }

  /**
   * Removes an edge to the graph
   * @param pEdge
   */
  inline void RemoveEdge(const int & idx)
  {
    m_Edges[idx] = NULL;
    m_Edges.erase(m_Edges.begin() + idx);
  }


  /**
   * Deletes the graph data
   */
  void Clear()
  {
    forEachAs(typename VertexMap, &m_Vertices, indexIter)
    {
      // delete each vertex
      typename std::map<int, Vertex<T> *>::iterator iter;
      for (iter = indexIter->second.begin(); iter != indexIter->second.end(); ++iter) {
        delete iter->second;
        iter->second = nullptr;
      }
    }
    m_Vertices.clear();

    forEach(typename std::vector<Edge<T> *>, &m_Edges)
    {
      delete *iter;
      *iter = nullptr;
    }
    m_Edges.clear();
  }

  /**
   * Gets the edges of this graph
   * @return graph edges
   */
  inline const std::vector<Edge<T> *> & GetEdges() const
  {
    return m_Edges;
  }

  /**
   * Gets the vertices of this graph
   * @return graph vertices
   */
  inline const VertexMap & GetVertices() const
  {
    return m_Vertices;
  }

protected:
  /**
   * Map of names to vector of vertices
   */
  VertexMap m_Vertices;

  /**
   * Edges of this graph
   */
  std::vector<Edge<T> *> m_Edges;
  /**
   * Serialization: class Graph
   */
  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
    std::cout << "Graph <- m_Edges; ";
    ar & BOOST_SERIALIZATION_NVP(m_Edges);
    std::cout << "Graph <- m_Vertices\n";
    ar & BOOST_SERIALIZATION_NVP(m_Vertices);
  }
};    // Graph<T>

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

class Mapper;
class ScanMatcher;

/**
 * Graph for graph SLAM algorithm
 */
class KARTO_EXPORT MapperGraph : public Graph<LocalizedRangeScan>
{
public:
  /**
   * Graph for graph SLAM
   * @param pMapper
   * @param rangeThreshold
   */
  MapperGraph(Mapper * pMapper, kt_double rangeThreshold);
  MapperGraph()
  {
  }
  /**
   * Destructor
   */
  virtual ~MapperGraph();

public:
  /**
   * Loop-closure attempts by outcome (REFLECTOR_SLAM.md §5.9, diagnosis). Not serialized.
   */
  struct LoopClosureStats
  {
    kt_int32u attempts = 0;
    kt_int32u rejectedCoarseResponse = 0;
    kt_int32u rejectedVariance = 0;
    kt_int32u rejectedFineResponse = 0;
    kt_int32u rejectedGate = 0;
    kt_int32u accepted = 0;
    // of those accepted, ridge matches that only constrain heading and across the ridge (L10)
    kt_int32u acceptedRidge = 0;
    // of the ridges, those whose response still peaked uniquely along the ridge (L11)
    kt_int32u acceptedPeak = 0;
    // near chains not matched (L12): linked too recently, or over the per-scan cap
    kt_int32u throttled = 0;
    kt_int32u capped = 0;
    // attempts whose coarse match used the reflector layer
    kt_int32u reflectorsActive = 0;
    // every attempt's coarse response, for choosing the threshold (offline_replay prints them)
    std::vector<kt_double> coarseResponses;
    // Every attempt in full (diagnostics; offline_replay writes them to <prefix>_gated.csv).
    struct Attempt
    {
      enum Outcome : kt_int32u { kAccepted = 0, kCoarseResponse, kVariance, kFineResponse, kGate };
      kt_double time = 0.0;
      kt_int32s scanId = -1;
      // the chain scan closest to the coarse pose, and its pose at the time of the match
      kt_int32s chainId = -1;
      kt_double chainTime = 0.0;
      Pose2 chainPose;
      // the search centre (the scan's pose before the match)
      Pose2 centre;
      Pose2 coarseMean;
      Matrix3 coarseCovariance;
      kt_double coarseResponse = 0.0;
      kt_double varianceMajor = 0.0;
      kt_double varianceMinor = 0.0;
      Pose2 fineMean;
      kt_double fineResponse = 0.0;
      kt_bool ridge = false;
      // L11's peak test along the ridge, when it ran: the best response's height above the
      // profile's median and the runner-up's (more than kPeakExclusion away), both relative to
      // the best; the peak's offset from the search centre along the ridge; its width.
      kt_bool peakTested = false;
      kt_bool peaked = false;
      kt_double peakContrast = 0.0;
      kt_double runnerUpContrast = 0.0;
      kt_double peakOffset = 0.0;
      kt_double peakSigma = 0.0;
      kt_int32u outcome = kAccepted;
    };
    std::vector<Attempt> attemptLog;
  };

  /**
   * Adds a vertex representing the given scan to the graph
   * @param pScan
   */
  Vertex<LocalizedRangeScan> * AddVertex(LocalizedRangeScan * pScan);

  /**
   * Creates an edge between the source scan vertex and the target scan vertex if it
   * does not already exist; otherwise return the existing edge
   * @param pSourceScan
   * @param pTargetScan
   * @param rIsNewEdge set to true if the edge is new
   * @return edge between source and target scan vertices
   */
  Edge<LocalizedRangeScan> * AddEdge(
    LocalizedRangeScan * pSourceScan,
    LocalizedRangeScan * pTargetScan,
    kt_bool & rIsNewEdge);

  /**
   * Link scan to last scan and nearby chains of scans
   * @param pScan
   * @param rCovariance uncertainty of match
   */
  void AddEdges(LocalizedRangeScan * pScan, const Matrix3 & rCovariance);

  /**
   * Tries to close a loop using the given scan with the scans from the given device
   * @param pScan
   * @param rSensorName
   */
  kt_bool TryCloseLoop(LocalizedRangeScan * pScan, const Name & rSensorName);

  /**
   * Gated match of a scan against a chain (REFLECTOR_SLAM.md §5.9): the loop matcher's wide
   * coarse search with the response and variance gates, the sequential matcher's fine match,
   * L2's covariance and L4's consistency gate. Used by loop closure and, with NearChainGated, by
   * near-chain linking; counts outcomes in rStats. rRidge: accepted as a ridge match (L10), whose
   * covariance leaves the position along the ridge free.
   */
  kt_bool MatchChainGated(
    LocalizedRangeScan * pScan, const LocalizedRangeScanVector & rChain,
    kt_double minimumCoarseResponse, kt_double minimumFineResponse, LoopClosureStats & rStats,
    Pose2 & rMean, Matrix3 & rCovariance, kt_bool & rRidge);

  /**
   * L4 (REFLECTOR_SLAM.md §5.9): whether a loop closure's correction of the scan agrees with the
   * current graph within the closure's covariance plus the drift possible over the path from the
   * chain to the scan (LoopClosureGate*). Always true with the gate off.
   */
  kt_bool ClosureConsistentWithGraph(
    const LocalizedRangeScanVector & rChain, LocalizedRangeScan * pScan,
    const Pose2 & rClosurePose, const Matrix3 & rCovariance);

  /**
   * Optimizes scan poses
   */
  void CorrectPoses();

  /**
   * Find "nearby" (no further than given distance away) scans through graph links
   * @param pScan
   * @param maxDistance
   */
  LocalizedRangeScanVector FindNearLinkedScans(LocalizedRangeScan * pScan, kt_double maxDistance);

  /**
   * Find "nearby" (no further than given distance away) vertices through graph links
   * @param pScan
   * @param maxDistance
   */
  std::vector<Vertex<LocalizedRangeScan> *> FindNearLinkedVertices(
    LocalizedRangeScan * pScan,
    kt_double maxDistance);

  /**
   * Find "nearby" (no further than given distance away) scans through graph links
   * @param pScan
   * @param maxDistance
   */
  LocalizedRangeScanVector FindNearByScans(Name name, const Pose2 refPose, kt_double maxDistance);

  /**
   * Find "nearby" (no further than given distance away) vertices through KD-tree
   * @param pScan
   * @param maxDistance
   */
  std::vector<Vertex<LocalizedRangeScan> *> FindNearByVertices(
    Name name, const Pose2 refPose,
    kt_double maxDistance);

  /**
   * Find closest scan to pose
   * @param pScan
   */
  Vertex<LocalizedRangeScan> * FindNearByScan(Name name, const Pose2 refPose);

  /**
   * Gets the graph's scan matcher
   * @return scan matcher
   */
  inline ScanMatcher * GetLoopScanMatcher() const
  {
    return m_pLoopScanMatcher;
  }


  inline const LoopClosureStats & GetLoopClosureStats() const
  {
    return m_LoopClosureStats;
  }

  // Near-chain links matched through MatchChainGated (NearChainGated), by outcome.
  inline const LoopClosureStats & GetNearChainStats() const
  {
    return m_NearChainStats;
  }

  // Wall time (s) spent in each phase since construction, for offline_replay's profiling and
  // the live node's /profiling/slam_scans.
  // match is inside near and loop; solve is inside loop and the periodic solve.
  struct PhaseSeconds
  {
    double near = 0.0;
    double loop = 0.0;
    double match = 0.0;
    double solve = 0.0;
    std::size_t nearChains = 0;
    std::size_t nearChainsMatched = 0;
  };
  inline const PhaseSeconds & GetPhaseSeconds() const
  {
    return m_PhaseSeconds;
  }

  /**
   * Create new scan matcher for graph
   * @param rangeThreshold
   */
  void UpdateLoopScanMatcher(kt_double rangeThreshold);

private:
  /**
   * Gets the vertex associated with the given scan
   * @param pScan
   * @return vertex of scan
   */
  inline Vertex<LocalizedRangeScan> * GetVertex(LocalizedRangeScan * pScan)
  {
    Name rName = pScan->GetSensorName();
    std::map<int, Vertex<LocalizedRangeScan> *>::iterator it = m_Vertices[rName].find(
      pScan->GetStateId());
    if (it != m_Vertices[rName].end()) {
      return it->second;
    } else {
      std::cout << "GetVertex: Failed to get vertex, idx " << pScan->GetStateId() <<
        " is not in m_Vertices." << std::endl;
      return nullptr;
    }
  }

  /**
   * Finds the closest scan in the vector to the given pose
   * @param rScans
   * @param rPose
   */
  LocalizedRangeScan * GetClosestScanToPose(
    const LocalizedRangeScanVector & rScans,
    const Pose2 & rPose) const;

  /**
   * Adds an edge between the two scans and labels the edge with the given mean and covariance
   * @param pFromScan
   * @param pToScan
   * @param rMean
   * @param rCovariance
   */
  void LinkScans(
    LocalizedRangeScan * pFromScan,
    LocalizedRangeScan * pToScan,
    const Pose2 & rMean,
    const Matrix3 & rCovariance);

  /**
   * Find nearby chains of scans and link them to scan if response is high enough
   * @param pScan
   * @param rMeans
   * @param rCovariances
   */
  // L12: the near chains to match for this scan (throttle and cap; all of them when both are off).
  std::vector<const LocalizedRangeScanVector *> SelectNearChains(
    LocalizedRangeScan * pScan, const std::vector<LocalizedRangeScanVector> & rNearChains);

  void LinkNearChains(
    LocalizedRangeScan * pScan, Pose2Vector & rMeans,
    std::vector<Matrix3> & rCovariances);

  // Near scan sets (NearScanSets): the matching reference is the nearest scans of earlier
  // passes, in any order, instead of chains of consecutive scans, which need dense scans along
  // the path. LinkNearChains and TryCloseLoop use these when it is on.
  void LinkNearScanSet(
    LocalizedRangeScan * pScan, Pose2Vector & rMeans,
    std::vector<Matrix3> & rCovariances);
  kt_bool TryCloseLoopScanSet(LocalizedRangeScan * pScan, const Name & rSensorName);
  // The count scans of rCandidates whose reference pose is nearest rPose.
  LocalizedRangeScanVector NearestScans(
    const LocalizedRangeScanVector & rCandidates, const Pose2 & rPose, kt_int32u count) const;
  // Adds the path from the previous scan to m_DistanceDriven.
  void UpdateDistanceDriven(LocalizedRangeScan * pScan);
  // Links pScan to the scan of rScans nearest its sensor position, unless already linked to it;
  // rMean is pScan's matched sensor pose. For a scan matched against rScans whose barycenters
  // may all be beyond LinkScanMaximumDistance of its own. Returns whether there is a link now.
  kt_bool LinkNearestBySensorPose(
    const LocalizedRangeScanVector & rScans, LocalizedRangeScan * pScan, const Pose2 & rMean,
    const Matrix3 & rCovariance);
  kt_bool HasEdges(LocalizedRangeScan * pScan);

  /**
   * Link the chain of scans to the given scan by finding the closest scan in the chain to the given scan
   * @param rChain
   * @param pScan
   * @param rMean
   * @param rCovariance
   */
  void LinkChainToScan(
    const LocalizedRangeScanVector & rChain,
    LocalizedRangeScan * pScan,
    const Pose2 & rMean,
    const Matrix3 & rCovariance);

  /**
   * L9 (REFLECTOR_SLAM.md §5.9): LinkChainToScan's link spread over the chain's chainScans
   * closest scans within the link distance (not already linked to pScan), each edge with the
   * covariance times the number of edges made.
   */
  void LinkChainToScanSpread(
    const LocalizedRangeScanVector & rChain, LocalizedRangeScan * pScan, const Pose2 & rPose,
    const Pose2 & rMean, const Matrix3 & rCovariance, kt_int32u chainScans);

  /**
   * Find chains of scans that are close to given scan
   * @param pScan
   * @return chains of scans
   */
  std::vector<LocalizedRangeScanVector> FindNearChains(LocalizedRangeScan * pScan);

  /**
   * Compute mean of poses weighted by covariances
   * @param rMeans
   * @param rCovariances
   * @return weighted mean
   */
  Pose2 ComputeWeightedMean(
    const Pose2Vector & rMeans,
    const std::vector<Matrix3> & rCovariances) const;

  /**
   * Tries to find a chain of scan from the given device starting at the
   * given scan index that could possibly close a loop with the given scan
   * @param pScan
   * @param rSensorName
   * @param rStartNum
   * @return chain that can possibly close a loop with given scan
   */
  LocalizedRangeScanVector FindPossibleLoopClosure(
    LocalizedRangeScan * pScan,
    const Name & rSensorName,
    kt_int32u & rStartNum);

private:
  /**
   * Mapper of this graph
   */
  Mapper * m_pMapper;

  /**
   * Scan matcher for loop closures
   */
  ScanMatcher * m_pLoopScanMatcher;

  /**
   * Traversal algorithm to find near linked scans
   */
  GraphTraversal<LocalizedRangeScan> * m_pTraversal;

  /**
   * Nodes added since the last periodic pose graph solve (see
   * Mapper::m_pEnablePeriodicPoseGraphSolve / m_pPeriodicSolveIntervalNodes). Not serialized;
   * a fresh replay after map load simply restarts the count at zero.
   */
  int m_NodesSinceLastPeriodicSolve = 0;

  // Origin given to the edges LinkScans creates next (LinkInfo::Origin), and loop-closure
  // statistics. Not serialized.
  kt_int32u m_LinkOrigin = LinkInfo::kOriginSequential;
  LoopClosureStats m_LoopClosureStats;
  LoopClosureStats m_NearChainStats;
  PhaseSeconds m_PhaseSeconds;

  // L12 near-chain throttle (REFLECTOR_SLAM.md §5.9). Path length of the added scans' odometric
  // poses, and per earlier scan the path length at the last match against a chain it was the
  // closest scan of. Not serialized: after a load every chain is simply due again.
  struct NearChainAttempt
  {
    kt_double lastAttempt = -std::numeric_limits<kt_double>::infinity();
    kt_double lastAccepted = -std::numeric_limits<kt_double>::infinity();
  };
  std::unordered_map<kt_int32s, NearChainAttempt> m_NearChainAttempts;
  kt_double m_DistanceDriven = 0.0;
  kt_bool m_HasLastNearChainPose = false;
  Pose2 m_LastNearChainPose;
  // LinkNearScanSet's throttle: m_DistanceDriven at its last accepted link.
  kt_double m_LastNearSetAccepted = -std::numeric_limits<kt_double>::infinity();

  /**
   * Serialization: class MapperGraph
   */
  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
    std::cout << "MapperGraph <- Graph; ";
    ar & BOOST_SERIALIZATION_BASE_OBJECT_NVP(Graph<LocalizedRangeScan>);
    std::cout << "MapperGraph <- m_pMapper; ";
    ar & BOOST_SERIALIZATION_NVP(m_pMapper);
    std::cout << "MapperGraph <- m_pLoopScanMatcher; ";
    ar & BOOST_SERIALIZATION_NVP(m_pLoopScanMatcher);
    std::cout << "MapperGraph <- m_pTraversal\n";
    ar & BOOST_SERIALIZATION_NVP(m_pTraversal);
  }
};    // MapperGraph

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

/**
 * Graph optimization algorithm
 */
class ScanSolver
{
public:
  /**
   * Vector of id-pose pairs
   */
  typedef std::vector<std::pair<kt_int32s, Pose2>> IdPoseVector;

  /**
   * Default constructor
   */
  ScanSolver()
  {
  }

  /**
   * Destructor
   */
  virtual ~ScanSolver()
  {
  }

public:
  /**
   * Solve!
   */
  virtual void Compute() = 0;

  virtual void Configure(rclcpp::Node::SharedPtr node) = 0;

  /**
   * Get corrected poses after optimization
   * @return optimized poses
   */
  virtual const IdPoseVector & GetCorrections() const = 0;

  /**
   * Adds a node to the solver
   */
  virtual void AddNode(Vertex<LocalizedRangeScan> * /*pVertex*/)
  {
  }

  /**
   * Removes a node from the solver
   */
  virtual void RemoveNode(kt_int32s /*id*/)
  {
  }

  /**
   * Adds a constraint to the solver
   */
  virtual void AddConstraint(Edge<LocalizedRangeScan> * /*pEdge*/)
  {
  }

  /**
   * Removes a constraint from the solver
   */
  virtual void RemoveConstraint(kt_int32s /*sourceId*/, kt_int32s /*targetId*/)
  {
  }

  /**
   * Resets the solver
   */
  virtual void Clear()
  {
  }

  /**
   * Resets the solver for reinitialization
   */
  virtual void Reset()
  {
  }

  /**
   * Get graph stored
   */
  virtual std::unordered_map<int, Eigen::Vector3d> * getGraph()
  {
    std::cout <<
      "getGraph method not implemented for this solver type. Graph visualization unavailable." <<
      std::endl;
    return nullptr;
  }

  /**
   * Modify a node's pose
   */
  virtual void ModifyNode(const int & unique_id, Eigen::Vector3d pose)
  {
    std::cout <<
      "ModifyNode method not implemented for this solver type. Manual loop closure unavailable." <<
      std::endl;
  }
  /**
   * Get node's yaw
   */
  virtual void GetNodeOrientation(const int & unique_id, double & pose)
  {
    std::cout << "GetNodeOrientation method not implemented for this solver type." << std::endl;
  }

  /**
   * Get the live, jointly-optimized sensor extrinsic (lidar<->base_link) offset estimates,
   * keyed by sensor name. Empty for solvers that don't support online extrinsic calibration,
   * or when the feature is disabled.
   */
  virtual const std::unordered_map<std::string, Pose2> & GetSensorOffsetCorrections() const
  {
    static const std::unordered_map<std::string, Pose2> empty;
    return empty;
  }

  /**
   * Get the marginal covariance of each sensor extrinsic offset estimate, keyed by sensor name.
   * Empty for solvers that don't support online extrinsic calibration, when the feature is
   * disabled, or before the first successful solve.
   */
  virtual const std::unordered_map<std::string, Eigen::Matrix3d> & GetSensorOffsetCovariances()
  const
  {
    static const std::unordered_map<std::string, Eigen::Matrix3d> empty;
    return empty;
  }

  /**
   * Get the frozen nominal (TF-derived) sensor extrinsic offset each sensor's prior was
   * anchored to, keyed by sensor name -- unlike GetSensorOffsetCorrections() this never changes
   * after being set once. Empty for solvers that don't support online extrinsic calibration, or
   * when the feature is disabled.
   */
  virtual const std::unordered_map<std::string, Pose2> & GetSensorNominalOffsets() const
  {
    static const std::unordered_map<std::string, Pose2> empty;
    return empty;
  }

  /**
   * Replace the sensor extrinsic estimate(s) by nominal * correction, the correction being
   * nominal^-1 * estimate in karto's sensor frame, clamped to the solver's limits; also kept
   * for sensors that are created later (InitializeSensorOffset). A persisted calibration at
   * startup, or the identity to reset. Returns true when an existing estimate changed: the
   * caller then feeds it back with MapperGraph::ApplySensorOffsetCorrections. The next solve
   * starts from it, so the graph's evidence still moves it from there.
   */
  virtual kt_bool SetSensorOffsetCorrection(const Pose2 & /*correction*/)
  {
    return false;
  }

  /**
   * Create the sensor's extrinsic estimate as soon as the sensor is known rather than at its
   * first edge, from its nominal (TF) offset and the correction last given to
   * SetSensorOffsetCorrection, so the very first scans use it. Returns false (estimate
   * untouched) when the solver does not calibrate extrinsics.
   */
  virtual kt_bool InitializeSensorOffset(
    const std::string & /*sensorName*/, const Pose2 & /*nominal*/, Pose2 & /*estimate*/)
  {
    return false;
  }

  /**
   * The parts of a sensor extrinsic estimate that are learned (or not) separately.
   */
  enum SensorOffsetComponent
  {
    SensorOffsetXY,
    SensorOffsetYaw
  };

  /**
   * Whether solves keep updating one component of the sensor extrinsic estimate. Off, its
   * current value (a seed, or what was learned so far) is frozen but still used. Returns false
   * (and does nothing) when the solver does not calibrate extrinsics.
   */
  virtual kt_bool SetSensorOffsetEstimation(
    SensorOffsetComponent /*component*/, kt_bool /*estimate*/)
  {
    return false;
  }

  /**
   * Whether that component is being updated (false when not calibrated at all).
   */
  virtual kt_bool GetSensorOffsetEstimation(SensorOffsetComponent /*component*/) const
  {
    return false;
  }

  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
  }
};    // ScanSolver
BOOST_SERIALIZATION_ASSUME_ABSTRACT(ScanSolver)
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

/**
 * Implementation of a correlation grid used for scan matching
 */
class CorrelationGrid : public Grid<kt_int8u>
{
public:
  /**
   * Destructor
   */
  virtual ~CorrelationGrid()
  {
    if (m_pKernel) {
      delete[] m_pKernel;
    }
  }

public:
  /**
   * Create a correlation grid of given size and parameters
   * @param width
   * @param height
   * @param resolution
   * @param smearDeviation
   * @return correlation grid
   */
  CorrelationGrid()
  {
  }
  static CorrelationGrid * CreateGrid(
    kt_int32s width,
    kt_int32s height,
    kt_double resolution,
    kt_double smearDeviation)
  {
    assert(resolution != 0.0);

    // +1 in case of roundoff
    kt_int32u borderSize = GetHalfKernelSize(smearDeviation, resolution) + 1;

    CorrelationGrid * pGrid = new CorrelationGrid(width, height, borderSize, resolution,
        smearDeviation);

    return pGrid;
  }

  /**
   * Gets the index into the data pointer of the given grid coordinate
   * @param rGrid
   * @param boundaryCheck
   * @return grid index
   */
  virtual kt_int32s GridIndex(const Vector2<kt_int32s> & rGrid, kt_bool boundaryCheck = true) const
  {
    kt_int32s x = rGrid.GetX() + m_Roi.GetX();
    kt_int32s y = rGrid.GetY() + m_Roi.GetY();

    return Grid<kt_int8u>::GridIndex(Vector2<kt_int32s>(x, y), boundaryCheck);
  }

  /**
   * Get the Region Of Interest (ROI)
   * @return region of interest
   */
  inline const Rectangle2<kt_int32s> & GetROI() const
  {
    return m_Roi;
  }

  /**
   * Sets the Region Of Interest (ROI)
   * @param roi
   */
  inline void SetROI(const Rectangle2<kt_int32s> & roi)
  {
    m_Roi = roi;
  }

  /**
   * Smear cell if the cell at the given point is marked as "occupied"
   * @param rGridPoint
   */
  inline void SmearPoint(const Vector2<kt_int32s> & rGridPoint)
  {
    assert(m_pKernel != NULL);

    int gridIndex = GridIndex(rGridPoint);
    if (GetDataPointer()[gridIndex] != GridStates_Occupied) {
      return;
    }

    kt_int32s halfKernel = m_KernelSize / 2;

    // apply kernel
    for (kt_int32s j = -halfKernel; j <= halfKernel; j++) {
      kt_int8u * pGridAdr =
        GetDataPointer(Vector2<kt_int32s>(rGridPoint.GetX(), rGridPoint.GetY() + j));

      kt_int32s kernelConstant = (halfKernel) + m_KernelSize * (j + halfKernel);

      // if a point is on the edge of the grid, there is no problem
      // with running over the edge of allowable memory, because
      // the grid has margins to compensate for the kernel size
      for (kt_int32s i = -halfKernel; i <= halfKernel; i++) {
        kt_int32s kernelArrayIndex = i + kernelConstant;

        kt_int8u kernelValue = m_pKernel[kernelArrayIndex];
        if (kernelValue > pGridAdr[i]) {
          // kernel value is greater, so set it to kernel value
          pGridAdr[i] = kernelValue;
        }
      }
    }
  }

protected:
  /**
   * Constructs a correlation grid of given size and parameters
   * @param width
   * @param height
   * @param borderSize
   * @param resolution
   * @param smearDeviation
   */
  CorrelationGrid(
    kt_int32u width, kt_int32u height, kt_int32u borderSize,
    kt_double resolution, kt_double smearDeviation)
  : Grid<kt_int8u>(width + borderSize * 2, height + borderSize * 2),
    m_SmearDeviation(smearDeviation),
    m_pKernel(NULL)
  {
    GetCoordinateConverter()->SetScale(1.0 / resolution);

    // setup region of interest
    m_Roi = Rectangle2<kt_int32s>(borderSize, borderSize, width, height);

    // calculate kernel
    CalculateKernel();
  }

  /**
   * Sets up the kernel for grid smearing.
   */
  virtual void CalculateKernel()
  {
    kt_double resolution = GetResolution();

    assert(resolution != 0.0);
    assert(m_SmearDeviation != 0.0);

    // min and max distance deviation for smearing;
    // will smear for two standard deviations, so deviation must be at least 1/2 of the resolution
    const kt_double MIN_SMEAR_DISTANCE_DEVIATION = 0.5 * resolution;
    const kt_double MAX_SMEAR_DISTANCE_DEVIATION = 10 * resolution;

    // check if given value too small or too big
    if (!math::InRange(m_SmearDeviation, MIN_SMEAR_DISTANCE_DEVIATION,
      MAX_SMEAR_DISTANCE_DEVIATION))
    {
      std::stringstream error;
      error << "Mapper Error:  Smear deviation too small:  Must be between " <<
        MIN_SMEAR_DISTANCE_DEVIATION <<
        " and " <<
        MAX_SMEAR_DISTANCE_DEVIATION;
      throw std::runtime_error(error.str());
    }

    // NOTE:  Currently assumes a two-dimensional kernel

    // +1 for center
    m_KernelSize = 2 * GetHalfKernelSize(m_SmearDeviation, resolution) + 1;

    // allocate kernel
    m_pKernel = new kt_int8u[m_KernelSize * m_KernelSize];
    if (m_pKernel == NULL) {
      throw std::runtime_error("Unable to allocate memory for kernel!");
    }

    // calculate kernel
    kt_int32s halfKernel = m_KernelSize / 2;
    for (kt_int32s i = -halfKernel; i <= halfKernel; i++) {
      for (kt_int32s j = -halfKernel; j <= halfKernel; j++) {
#ifdef WIN32
        kt_double distanceFromMean = _hypot(i * resolution, j * resolution);
#else
        kt_double distanceFromMean = hypot(i * resolution, j * resolution);
#endif
        kt_double z = exp(-0.5 * pow(distanceFromMean / m_SmearDeviation, 2));

        kt_int32u kernelValue = static_cast<kt_int32u>(math::Round(z * GridStates_Occupied));
        assert(math::IsUpTo(kernelValue, static_cast<kt_int32u>(255)));

        int kernelArrayIndex = (i + halfKernel) + m_KernelSize * (j + halfKernel);
        m_pKernel[kernelArrayIndex] = static_cast<kt_int8u>(kernelValue);
      }
    }
  }

  /**
   * Computes the kernel half-size based on the smear distance and the grid resolution.
   * Computes to two standard deviations to get 95% region and to reduce aliasing.
   * @param smearDeviation
   * @param resolution
   * @return kernel half-size based on the parameters
   */
  static kt_int32s GetHalfKernelSize(kt_double smearDeviation, kt_double resolution)
  {
    assert(resolution != 0.0);

    return static_cast<kt_int32s>(math::Round(2.0 * smearDeviation / resolution));
  }

private:
  /**
   * The point readings are smeared by this value in X and Y to create a smoother response.
   * Default value is 0.03 meters.
   */
  kt_double m_SmearDeviation;

  // Size of one side of the kernel
  kt_int32s m_KernelSize;

  // Cached kernel for smearing
  kt_int8u * m_pKernel;

  // region of interest
  Rectangle2<kt_int32s> m_Roi;
  /**
   * Serialization: class CorrelationGrid
   */
  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
    ar & BOOST_SERIALIZATION_BASE_OBJECT_NVP(Grid<kt_int8u>);
    ar & BOOST_SERIALIZATION_NVP(m_SmearDeviation);
    ar & BOOST_SERIALIZATION_NVP(m_KernelSize);
    if (Archive::is_loading::value) {
      m_pKernel = new kt_int8u[m_KernelSize * m_KernelSize];
    }
    ar & boost::serialization::make_array<kt_int8u>(m_pKernel, m_KernelSize * m_KernelSize);
    ar & BOOST_SERIALIZATION_NVP(m_Roi);
  }
};    // CorrelationGrid
BOOST_SERIALIZATION_ASSUME_ABSTRACT(CorrelationGrid)
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

/**
 * Scan matcher
 */
class KARTO_EXPORT ScanMatcher
{
public:
  ScanMatcher()
  {
  }
  /**
   * Destructor
   */
  virtual ~ScanMatcher();

public:
  /**
   * Parallelize scan matching
   */
  void operator()(const kt_double & y) const;

  /**
   * Create a scan matcher with the given parameters
   */
  static ScanMatcher * Create(
    Mapper * pMapper,
    kt_double searchSize,
    kt_double resolution,
    kt_double smearDeviation,
    kt_double rangeThreshold);

  /**
   * Match given scan against set of scans
   * @param pScan scan being scan-matched
   * @param rBaseScans set of scans whose points will mark cells in grid as being occupied
   * @param rMean output parameter of mean (best pose) of match
   * @param rCovariance output parameter of covariance of match
   * @param doPenalize whether to penalize matches further from the search center
   * @param doRefineMatch whether to do finer-grained matching if coarse match is good (default is true)
   * @return strength of response
   */
  template<class T = LocalizedRangeScanVector>
  kt_double MatchScan(
    LocalizedRangeScan * pScan,
    const T & rBaseScans,
    Pose2 & rMean, Matrix3 & rCovariance,
    kt_bool doPenalize = true,
    kt_bool doRefineMatch = true);

  /**
   * After the fine stage (from coarseHeading to rMean): if it turned the heading and
   * FineResearchOffset is wider than the fine stage's cell, search the position again at the
   * new heading, keep the shift along the axes the scan fixes, then run the fine stage again.
   * Returns the response of the last search.
   */
  kt_double ResearchAtFineHeading(
    LocalizedRangeScan * pScan, kt_double coarseHeading, kt_bool doPenalize, Pose2 & rMean,
    Matrix3 & rCovariance, kt_double response);

  /**
   * Finds the best pose for the scan centering the search in the correlation grid
   * at the given pose and search in the space by the vector and angular offsets
   * in increments of the given resolutions
   * @param pScan scan to match against correlation grid
   * @param rSearchCenter the center of the search space
   * @param rSearchSpaceOffset searches poses in the area offset by this vector around search center
   * @param rSearchSpaceResolution how fine a granularity to search in the search space
   * @param searchAngleOffset searches poses in the angles offset by this angle around search center
   * @param searchAngleResolution how fine a granularity to search in the angular search space
   * @param doPenalize whether to penalize matches further from the search center
   * @param rMean output parameter of mean (best pose) of match
   * @param rCovariance output parameter of covariance of match
   * @param doingFineMatch whether to do a finer search after coarse search
   * @return strength of response
   */
  kt_double CorrelateScan(
    LocalizedRangeScan * pScan,
    const Pose2 & rSearchCenter,
    const Vector2<kt_double> & rSearchSpaceOffset,
    const Vector2<kt_double> & rSearchSpaceResolution,
    kt_double searchAngleOffset,
    kt_double searchAngleResolution,
    kt_bool doPenalize,
    Pose2 & rMean,
    Matrix3 & rCovariance,
    kt_bool doingFineMatch);

  /**
   * Computes the positional covariance of the best pose
   * @param rBestPose
   * @param bestResponse
   * @param rSearchCenter
   * @param rSearchSpaceOffset
   * @param rSearchSpaceResolution
   * @param searchAngleResolution
   * @param rCovariance
   */
  void ComputePositionalCovariance(
    const Pose2 & rBestPose,
    kt_double bestResponse,
    const Pose2 & rSearchCenter,
    const Vector2<kt_double> & rSearchSpaceOffset,
    const Vector2<kt_double> & rSearchSpaceResolution,
    kt_double searchAngleResolution,
    Matrix3 & rCovariance);

  /**
   * Computes the angular covariance of the best pose
   * @param rBestPose
   * @param bestResponse
   * @param rSearchCenter
   * @param searchAngleOffset
   * @param searchAngleResolution
   * @param rCovariance
   */
  void ComputeAngularCovariance(
    const Pose2 & rBestPose,
    kt_double bestResponse,
    const Pose2 & rSearchCenter,
    kt_double searchAngleOffset,
    kt_double searchAngleResolution,
    Matrix3 & rCovariance);

  /**
   * Gets the correlation grid data (for debugging)
   * @return correlation grid
   */
  inline CorrelationGrid * GetCorrelationGrid() const
  {
    return m_pCorrelationGrid;
  }

  /**
   * What the reflector layer did in the last penalized match, i.e. the sequential match of a
   * new scan (linking near chains and loop closure match without the odometry penalty).
   */
  struct ReflectorMatchStats
  {
    kt_bool active = false;
    kt_int32u scanPoints = 0;
    kt_int32u referencePoints = 0;
    kt_int32u matched = 0;
    kt_double response = 0.0;
    // Information fusion (§5.5): the reflector estimate was fused, or rejected by the gate with
    // squared Mahalanobis distance gateD2.
    kt_bool fused = false;
    kt_bool gated = false;
    kt_double gateD2 = 0.0;
  };

  inline const ReflectorMatchStats & GetLastReflectorStats() const
  {
    return m_LastReflectorStats;
  }

  /**
   * The last online sequential match (REFLECTOR_SLAM.md 5.10, S0): the odometry prediction it
   * searched around, the scan-only estimate and its covariance, and the pose taken, which is
   * the scan estimate fused with the odometry prior when OdometryPriorFusion is on.
   */
  struct MatchDiagnostics
  {
    kt_bool valid = false;
    Pose2 predicted;
    Pose2 scanMean;
    Matrix3 scanCovariance;
    Pose2 mean;
    Matrix3 poseCovariance;
    kt_bool prior = false;
    kt_bool priorGated = false;
    kt_double priorD2 = 0.0;
  };

  inline const MatchDiagnostics & GetLastMatch() const
  {
    return m_LastMatch;
  }

  /**
   * Write every candidate pose of every search to this stream (diagnostics, offline_replay
   * --surface): time, fine pass, score source, search centre, candidate, penalized and raw
   * response. nullptr stops.
   */
  inline void SetSurfaceDump(std::ostream * pStream)
  {
    m_pSurfaceDump = pStream;
  }

  /**
   * Write each coarse search's position grid to this stream (diagnostics, offline_replay
   * --loop-surface): a header line "S time centre_x centre_y centre_heading nx ny resolution
   * x0 y0" (x0, y0 the world position of cell 0,0), then ny lines of nx responses (one per
   * row of y), each the best over the searched headings. Far smaller than SetSurfaceDump's every
   * candidate, for the loop matcher's wide searches. nullptr stops.
   */
  inline void SetPositionSurfaceDump(std::ostream * pStream)
  {
    m_pPositionSurfaceDump = pStream;
  }

  /**
   * The last coarse search's best response per position over all headings (cells not searched
   * hold 0). Valid until the next coarse search.
   */
  inline const Grid<kt_double> * GetSearchSpaceProbs() const
  {
    return m_pSearchSpaceProbs;
  }

  // Whether the last match, of any kind, used the reflector layer.
  inline kt_bool LastMatchUsedReflectors() const
  {
    return m_ReflectorsActive;
  }

private:
  /**
   * Marks cells where scans' points hit as being occupied
   * @param rScans scans whose points will mark cells in grid as being occupied
   * @param viewPoint do not add points that belong to scans "opposite" the view point
   */
  void AddScans(const LocalizedRangeScanVector & rScans, Vector2<kt_double> viewPoint);
  void AddScans(const LocalizedRangeScanMap & rScans, Vector2<kt_double> viewPoint);

  /**
   * Marks cells where scans' points hit as being occupied.  Can smear points as they are added.
   * @param pScan scan whose points will mark cells in grid as being occupied
   * @param viewPoint do not add points that belong to scans "opposite" the view point
   * @param doSmear whether the points will be smeared
   */
  void AddScan(
    LocalizedRangeScan * pScan, const Vector2<kt_double> & rViewPoint,
    kt_bool doSmear = true);

  /**
   * Compute which points in a scan are on the same side as the given viewpoint
   * @param pScan
   * @param rViewPoint
   * @return points on the same side
   */
  PointVectorDouble FindValidPoints(
    LocalizedRangeScan * pScan,
    const Vector2<kt_double> & rViewPoint) const;

  // Karto's odometry penalty for a candidate offset from the search centre.
  kt_double Penalty(kt_double squaredDistance, kt_double angleOffset) const;

  /**
   * After an online sequential match: record the diagnostics and, with OdometryPriorFusion,
   * replace rMean by the scan estimate fused with the odometry prediction. rCovariance stays
   * the scan's (the graph gets odometry from its own edges).
   */
  void FinishSequentialMatch(
    LocalizedRangeScan * pScan, const Pose2 & rPredicted, Pose2 & rMean,
    const Matrix3 & rCovariance);

  /**
   * Get response at given position for given rotation (only look up valid points)
   * @param angleIndex
   * @param gridPositionIndex
   * @return response
   */
  kt_double GetResponse(kt_int32u angleIndex, kt_int32s gridPositionIndex) const;

  /**
   * Score of a candidate pose before the odometry penalty (REFLECTOR_SLAM.md §5.3):
   *   R = (g R_geom + w R_refl) / (g + w),  g = UseGeometry, w = ReflectorWeight,
   * or R_geom alone while the reflector layer is inactive, so matching is then exactly stock.
   * rAccept gets the response the match is accepted on: R_geom, or R_refl without geometry.
   * @param angleIndex
   * @param gridPositionIndex index of the pose position in the geometry grid
   * @param reflectorGridIndex index of the pose position in the reflector grid
   * @param rAccept
   */
  kt_double GetScore(
    kt_int32u angleIndex, kt_int32s gridPositionIndex, kt_int32s reflectorGridIndex,
    kt_double & rAccept) const;

  /**
   * R_refl = min(S, K) / K with S the weighted, normalized reflector grid values under the
   * scan's reflector points rotated by the given angle.
   */
  kt_double GetReflectorResponse(kt_int32u angleIndex, kt_int32s reflectorGridIndex) const;

  /**
   * Index of a world position in the reflector grid (its border differs from the geometry
   * grid's because the smear kernel does), or 0 while the layer is inactive.
   */
  kt_int32s ReflectorGridIndex(const Vector2<kt_double> & rPosition) const;

  /**
   * Sets up the reflector layer for one match: the grid, the scan's reflector weights and
   * whether this match uses reflectors at all. Reference points go in through AddScan.
   */
  void PrepareReflectors(LocalizedRangeScan * pScan);

  /**
   * Per-angle grid index offsets of the scan's reflector points, like
   * GridIndexLookup::ComputeOffsets for the range points.
   */
  void ComputeReflectorOffsets(
    LocalizedRangeScan * pScan, kt_double angleCenter, kt_double angleOffset,
    kt_double angleResolution);

  /**
   * Number of the scan's reflector points that land on a reference reflector (grid value of
   * at least half of occupied) at the given sensor pose.
   */
  kt_int32u CountMatchedReflectors(LocalizedRangeScan * pScan, const Pose2 & rSensorPose) const;

  /**
   * Whether this matcher may use reflectors: the sequential matcher (which also links near
   * chains and does loop closure's fine match), and the loop matcher with
   * ReflectorsInLoopClosure.
   */
  kt_bool ReflectorsAllowed() const;

  // Which response the search scores: the combined score, or one source alone (§5.5).
  enum class ScoreSource { Combined, Geometry, Reflector };

  struct SourceEstimate
  {
    Pose2 mean;
    Matrix3 covariance;
    kt_double response = 0.0;
    kt_bool valid = false;
  };

  /**
   * Pose and full 3x3 covariance of one source's response surface: coarse search over the
   * whole window (position block and position-heading coupling, from the poses within the
   * relative window), then the fine search (refined mean, heading variance at that position).
   */
  SourceEstimate EstimateSource(
    ScoreSource source, LocalizedRangeScan * pScan, const Pose2 & rSearchCenter,
    const Vector2<kt_double> & rCoarseSearchOffset,
    const Vector2<kt_double> & rCoarseSearchResolution, kt_bool doPenalize,
    kt_bool doRefineMatch);

  /**
   * Information-aware matching (§5.5): geometry and reflector estimates, consistency gate,
   * fusion by covariance. Returns the geometry response to accept the match on, or a negative
   * value when there is no geometry match, for the stock search to take over.
   */
  kt_double MatchInformation(
    LocalizedRangeScan * pScan, const Pose2 & rSearchCenter,
    const Vector2<kt_double> & rCoarseSearchOffset,
    const Vector2<kt_double> & rCoarseSearchResolution, kt_bool doPenalize,
    kt_bool doRefineMatch, Pose2 & rMean, Matrix3 & rCovariance);

protected:
  /**
   * Default constructor
   */
  explicit ScanMatcher(Mapper * pMapper)
  : m_pMapper(pMapper),
    m_pCorrelationGrid(NULL),
    m_pSearchSpaceProbs(NULL),
    m_pGridLookup(NULL),
    m_pPoseResponse(NULL),
    m_doPenalize(false)
  {
  }

private:
  Mapper * m_pMapper;
  CorrelationGrid * m_pCorrelationGrid;
  Grid<kt_double> * m_pSearchSpaceProbs;
  GridIndexLookup<kt_int8u> * m_pGridLookup;
  std::pair<kt_double, Pose2> * m_pPoseResponse;
  std::vector<kt_double> m_xPoses;
  std::vector<kt_double> m_yPoses;
  Pose2 m_rSearchCenter;
  kt_double m_searchAngleOffset;
  kt_int32u m_nAngles;
  kt_double m_searchAngleResolution;
  kt_bool m_doPenalize;

  // Reflector layer, rebuilt for every match and never serialized: a scan matcher loaded with
  // a map starts with these defaults.
  CorrelationGrid * m_pReflectorGrid = nullptr;
  kt_double m_ReflectorGridSmear = 0.0;
  // Per angle index, the grid index offset of every reflector point of the scan being matched.
  std::vector<std::vector<kt_int32s>> m_ReflectorOffsets;
  std::vector<kt_double> m_ReflectorWeights;
  // Reflectors wanted for this match (enabled, and the scan has reflector points) ...
  kt_bool m_ReflectorsWanted = false;
  // ... and active (the reference also put reflector points into the grid).
  kt_bool m_ReflectorsActive = false;
  kt_int32u m_ReferenceReflectorCount = 0;
  kt_bool m_UseGeometry = true;
  kt_double m_ReflectorWeight = 0.0;
  kt_double m_ReflectorCap = 1.0;
  // Parallel to m_pPoseResponse during CorrelateScan: the penalized acceptance response.
  kt_double * m_pAcceptResponse = nullptr;
  ReflectorMatchStats m_LastReflectorStats;
  MatchDiagnostics m_LastMatch;
  std::ostream * m_pSurfaceDump = nullptr;
  std::ostream * m_pPositionSurfaceDump = nullptr;
  ScoreSource m_ScoreSource = ScoreSource::Combined;
  // Set by EstimateSource: CorrelateScan's coarse pass then also leaves the full covariance here.
  kt_bool m_ComputeFullCovariance = false;
  Matrix3 m_FullCovariance;

  /**
   * Serialization: class ScanMatcher
   */
  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
    ar & BOOST_SERIALIZATION_NVP(m_pMapper);
    ar & BOOST_SERIALIZATION_NVP(m_pCorrelationGrid);
    ar & BOOST_SERIALIZATION_NVP(m_pSearchSpaceProbs);
    ar & BOOST_SERIALIZATION_NVP(m_pGridLookup);
    ar & BOOST_SERIALIZATION_NVP(m_xPoses);
    ar & BOOST_SERIALIZATION_NVP(m_yPoses);
    ar & BOOST_SERIALIZATION_NVP(m_rSearchCenter);
    ar & BOOST_SERIALIZATION_NVP(m_searchAngleResolution);
    ar & BOOST_SERIALIZATION_NVP(m_nAngles);
    ar & BOOST_SERIALIZATION_NVP(m_searchAngleResolution);
    ar & BOOST_SERIALIZATION_NVP(m_doPenalize);

    // Note - m_pPoseResponse is generally only ever defined within the
    // execution of ScanMatcher::CorrelateScan and used as a temporary
    // accumulator for multithreaded matching results. It would normally
    // not make sense to serialize, but we don't want to break compatibility
    // with previously serialized data. Gen some dummy data that we free
    // immediately after so that we don't alloc here and leak.
    kt_int32u poseResponseSize =
      static_cast<kt_int32u>(m_xPoses.size() * m_yPoses.size() * m_nAngles);

    // We could check first if m_pPoseResponse == nullptr for good measure, but
    // based on the codepaths it should always be freed and set to null outside of
    // any execution of ScanMatcher::CorrelateScan, so go ahead and alloc here.
    m_pPoseResponse = new std::pair<kt_double, Pose2>[poseResponseSize];
    ar & boost::serialization::make_array<std::pair<kt_double, Pose2>>(m_pPoseResponse,
      poseResponseSize);

    // Aaaand now, clean up the dummy data
    delete[] m_pPoseResponse;
    m_pPoseResponse = nullptr;
  }
};    // ScanMatcher

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

class ScanManager;

/**
 * Manages the devices for the mapper
 */
class KARTO_EXPORT MapperSensorManager
//: public SensorManager // was commented out, works with it in, but I'll leave out for now...
{
public:
  typedef std::map<Name, ScanManager *> ScanManagerMap;
  /**
   * Constructor
   */
  MapperSensorManager(kt_int32u runningBufferMaximumSize, kt_double runningBufferMaximumDistance)
  : m_RunningBufferMaximumSize(runningBufferMaximumSize),
    m_RunningBufferMaximumDistance(runningBufferMaximumDistance),
    m_NextScanId(0)
  {
  }

  MapperSensorManager()
  {
  }

  /**
   * Destructor
   */
  virtual ~MapperSensorManager()
  {
    Clear();
  }

public:
  /**
   * Registers a sensor (with given name); do
   * nothing if device already registered
   * @param rSensorName
   */
  void RegisterSensor(const Name & rSensorName);

  /**
   * Gets scan from given sensor with given ID
   * @param rSensorName
   * @param scanIndex
   * @return localized range scan
   */
  LocalizedRangeScan * GetScan(const Name & rSensorName, kt_int32s scanIndex);

  /**
   * Gets names of all sensors
   * @return sensor names
   */
  inline std::vector<Name> GetSensorNames()
  {
    std::vector<Name> deviceNames;
    const_forEach(ScanManagerMap, &m_ScanManagers)
    {
      deviceNames.push_back(iter->first);
    }

    return deviceNames;
  }

  /**
   * Gets last scan of given sensor
   * @param rSensorName
   * @return last localized range scan of sensor
   */
  LocalizedRangeScan * GetLastScan(const Name & rSensorName);

  /**
   * Sets the last scan of device of given scan
   * @param pScan
   */
  void SetLastScan(LocalizedRangeScan * pScan);

  /**
   * Clears the laser scan of device
   * @param pScan
   */
  void ClearLastScan(LocalizedRangeScan* pScan);

  /**
   * Clears the laser scan of device name
   * @param pScan
   */
  void ClearLastScan(const Name& name);

  /**
   * Gets the scan with the given unique id
   * @param id
   * @return scan
   */
  inline LocalizedRangeScan * GetScan(kt_int32s id)
  {
    std::map<int, LocalizedRangeScan *>::iterator it = m_Scans.find(id);
    if (it != m_Scans.end()) {
      return it->second;
    } else {
      std::cout << "GetScan: id " << id <<
        " does not exist in m_scans, cannot retrieve it." << std::endl;
      return nullptr;
    }
  }

  /**
   * Adds scan to scan vector of device that recorded scan
   * @param pScan
   */
  void AddScan(LocalizedRangeScan * pScan);

  /**
   * Adds scan to running scans of device that recorded scan
   * @param pScan
   */
  void AddRunningScan(LocalizedRangeScan * pScan);

  /**
   * Finds and replaces a scan from m_scans with NULL
   * @param pScan
   */
  void RemoveScan(LocalizedRangeScan * pScan);

  /**
   * Gets scans of device
   * @param rSensorName
   * @return scans of device
   */
  LocalizedRangeScanMap & GetScans(const Name & rSensorName);

  /**
   * Gets running scans of device
   * @param rSensorName
   * @return running scans of device
   */
  LocalizedRangeScanVector & GetRunningScans(const Name & rSensorName);

  /**
   * Clears running scans of device
   */
  void ClearRunningScans(const Name & rSensorName);

  /**
   * Gets the running scan buffer size of device
   */
  kt_int32u GetRunningScanBufferSize(const Name & rSensorName);

  /**
   * Sets the running scan buffer size for all devices
   * @param rScanBufferSize
   */
  void SetRunningScanBufferSize(kt_int32u rScanBufferSize);

  /**
   * Sets the running scan buffer maximum distance for all devices
   * @param rScanBufferMaxDistance
   */
  void SetRunningScanBufferMaximumDistance(kt_double rScanBufferMaxDistance);

  /**
   * Gets all scans of all devices
   * @return all scans of all devices
   */
  LocalizedRangeScanVector GetAllScans();

  /**
   * Deletes all scan managers of all devices
   */
  void Clear();

  /**
   * Whether the device has a scan manager yet (GetScans etc. need one)
   * @param rSensorName
   */
  inline kt_bool HasScanManager(const Name & rSensorName) const
  {
    return m_ScanManagers.find(rSensorName) != m_ScanManagers.end();
  }

private:
  /**
   * Get scan manager for localized range scan
   * @return ScanManager
   */
  inline ScanManager * GetScanManager(LocalizedRangeScan * pScan)
  {
    return GetScanManager(pScan->GetSensorName());
  }

  /**
   * Get scan manager for id
   * @param rSensorName
   * @return ScanManager
   */
  inline ScanManager * GetScanManager(const Name & rSensorName)
  {
    if (m_ScanManagers.find(rSensorName) != m_ScanManagers.end()) {
      return m_ScanManagers[rSensorName];
    }

    return NULL;
  }

  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
    std::cout << "MapperSensorManager <- m_ScanManagers; ";
    ar & BOOST_SERIALIZATION_NVP(m_ScanManagers);
    ar & BOOST_SERIALIZATION_NVP(m_RunningBufferMaximumSize);
    ar & BOOST_SERIALIZATION_NVP(m_RunningBufferMaximumDistance);
    ar & BOOST_SERIALIZATION_NVP(m_NextScanId);
    std::cout << "MapperSensorManager <- m_Scans\n";
    ar & BOOST_SERIALIZATION_NVP(m_Scans);
  }

private:
  // map from device ID to scan data
  ScanManagerMap m_ScanManagers;

  kt_int32u m_RunningBufferMaximumSize;
  kt_double m_RunningBufferMaximumDistance;

  kt_int32s m_NextScanId;

  std::map<int, LocalizedRangeScan *> m_Scans;
};    // MapperSensorManager

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

/**
 * Graph SLAM mapper. Creates a map given a set of LocalizedRangeScans
 * The current Karto implementation is a proprietary, high-performance
 * scan-matching algorithm that constructs a map from individual range scans and corrects for
 * errors in the range and odometry data.
 *
 * The following parameters can be set on the Mapper.
 *
 *  \a UseScanMatching (ParameterBool)\n
 *     When set to true, the mapper will use a scan matching algorithm. In most real-world situations
 *     this should be set to true so that the mapper algorithm can correct for noise and errors in
 *     odometry and scan data. In some simulator environments where the simulated scan and odometry
 *     data are very accurate, the scan matching algorithm can produce worse results. In those cases
 *     set to false to improve results.
 *     Default value is true.
 *
 *  \a UseScanBarycenter (ParameterBool)\n
 *
 *  \a UseResponseExpansion (ParameterBool)\n
 *
 *  \a RangeThreshold (ParameterDouble - meters)\n
 *     The range threshold is used to truncate range scan distance measurement readings.  The threshold should
 *     be set such that adjacent range readings in a scan will generally give "solid" coverage of objects.
 *
 *     \image html doxygen/RangeThreshold.png
 *     \image latex doxygen/RangeThreshold.png "" width=3in
 *
 *     Having solid coverage depends on the map resolution and the angular resolution of the range scan device.
 *     The following are the recommended threshold values for the corresponding map resolution and range finder
 *     resolution values:
 *
 *     <table border=0>
 *      <tr>
 *       <td><b>Map Resolution</b></td>
 *       <td colspan=3 align=center><b>Laser Angular Resolution</b></td>
 *      </tr>
 *      <tr>
 *       <td></td>
 *       <td align=center><b>1.0 degree</b></td>
 *       <td align=center><b>0.5 degree</b></td>
 *       <td align=center><b>0.25 degree</b></td>
 *      </tr>
 *      <tr>
 *       <td align=center><b>0.1</b></td>
 *       <td align=center>5.7m</td>
 *       <td align=center>11.4m</td>
 *       <td align=center>22.9m</td>
 *      </tr>
 *      <tr>
 *       <td align=center><b>0.05</b></td>
 *       <td align=center>2.8m</td>
 *       <td align=center>5.7m</td>
 *       <td align=center>11.4m</td>
 *      </tr>
 *      <tr>
 *       <td align=center><b>0.01</b></td>
 *       <td align=center>0.5m</td>
 *       <td align=center>1.1m</td>
 *       <td align=center>2.3m</td>
 *      </tr>
 *     </table>
 *
 *     Note that the value of RangeThreshold should be adjusted taking into account the values of
 *     MinimumTravelDistance and MinimumTravelHeading (see also below).  By incorporating scans
 *     into the map more frequently, the RangeThreshold value can be increased as the additional scans
 *     will "fill in" the gaps of objects at greater distances where there is less solid coverage.
 *
 *     Default value is 12.0 (meters).
 *
 *  \a MinimumTravelDistance (ParameterDouble - meters)\n
 *     Sets the minimum travel between scans. If a new scan's position is more than minimumDistance from
 *     the previous scan, the mapper will use the data from the new scan. Otherwise, it will discard the
 *     new scan if it also does not meet the minimum change in heading requirement.
 *     For performance reasons, generally it is a good idea to only process scans if the robot
 *     has moved a reasonable amount.
 *     Default value is 0.3 (meters).
 *
 *  \a MinimumTravelHeading (ParameterDouble - radians)\n
 *     Sets the minimum heading change between scans. If a new scan's heading is more than minimumHeading from
 *     the previous scan, the mapper will use the data from the new scan. Otherwise, it will discard the
 *     new scan if it also does not meet the minimum travel distance requirement.
 *     For performance reasons, generally it is a good idea to only process scans if the robot
 *     has moved a reasonable amount.
 *     Default value is 0.08726646259971647 (radians) - 5 degrees.
 *
 *  \a ScanBufferSize (ParameterIn32u - size)\n
 *     Scan buffer size is the length of the scan chain stored for scan matching.
 *     "ScanBufferSize" should be set to approximately "ScanBufferMaximumScanDistance" / "MinimumTravelDistance".
 *     The idea is to get an area approximately 20 meters long for scan matching.
 *     For example, if we add scans every MinimumTravelDistance = 0.3 meters, then "ScanBufferSize"
 *     should be 20 / 0.3 = 67.)
 *     Default value is 67.
 *
 *  \a ScanBufferMaximumScanDistance (ParameterDouble - meters)\n
 *     Scan buffer maximum scan distance is the maximum distance between the first and last scans
 *     in the scan chain stored for matching.
 *     Default value is 20.0.
 *
 *  \a CorrelationSearchSpaceDimension (ParameterDouble - meters)\n
 *     The size of the correlation grid used by the matcher.
 *     Default value is 0.3 meters which tells the matcher to use a 30cm x 30cm grid.
 *
 *  \a CorrelationSearchSpaceResolution (ParameterDouble - meters)\n
 *     The resolution (size of a grid cell) of the correlation grid.
 *     Default value is 0.01 meters.
 *
 *  \a CorrelationSearchSpaceSmearDeviation (ParameterDouble - meters)\n
 *     The robot position is smeared by this value in X and Y to create a smoother response.
 *     Default value is 0.03 meters.
 *
 *  \a LinkMatchMinimumResponseFine (ParameterDouble - probability (>= 0.0, <= 1.0))\n
 *     Scans are linked only if the correlation response value is greater than this value.
 *     Default value is 0.4
 *
 *  \a LinkScanMaximumDistance (ParameterDouble - meters)\n
 *     Maximum distance between linked scans.  Scans that are farther apart will not be linked
 *     regardless of the correlation response value.
 *     Default value is 6.0 meters.
 *
 *  \a LoopSearchSpaceDimension (ParameterDouble - meters)\n
 *     Dimension of the correlation grid used by the loop closure detection algorithm
 *     Default value is 4.0 meters.
 *
 *  \a LoopSearchSpaceResolution (ParameterDouble - meters)\n
 *     Coarse resolution of the correlation grid used by the matcher to determine a possible
 *     loop closure.
 *     Default value is 0.05 meters.
 *
 *  \a LoopSearchSpaceSmearDeviation (ParameterDouble - meters)\n
 *     Smearing distance in the correlation grid used by the matcher to determine a possible
 *     loop closure match.
 *     Default value is 0.03 meters.
 *
 *  \a LoopSearchMaximumDistance (ParameterDouble - meters)\n
 *     Scans less than this distance from the current position will be considered for a match
 *     in loop closure.
 *     Default value is 4.0 meters.
 *
 *  \a LoopMatchMinimumChainSize (ParameterIn32s)\n
 *     When the loop closure detection finds a candidate it must be part of a large
 *     set of linked scans. If the chain of scans is less than this value we do not attempt
 *     to close the loop.
 *     Default value is 10.
 *
 *  \a LoopMatchMaximumVarianceCoarse (ParameterDouble)\n
 *     The co-variance values for a possible loop closure have to be less than this value
 *     to consider a viable solution. This applies to the coarse search.
 *     Default value is 0.16.
 *
 *  \a LoopMatchMinimumResponseCoarse (ParameterDouble - probability (>= 0.0, <= 1.0))\n
 *     If response is larger then this then initiate loop closure search at the coarse resolution.
 *     Default value is 0.7.
 *
 *  \a LoopMatchMinimumResponseFine (ParameterDouble - probability (>= 0.0, <= 1.0))\n
 *     If response is larger then this then initiate loop closure search at the fine resolution.
 *     Default value is 0.5.
 */

struct LocalizationScanVertex
{
  LocalizationScanVertex() {}
  LocalizationScanVertex(const LocalizationScanVertex & obj) {scan = obj.scan; vertex = obj.vertex;}
  LocalizedRangeScan * scan;
  Vertex<LocalizedRangeScan> * vertex;
};

typedef std::queue<LocalizationScanVertex> LocalizationScanVertices;

class KARTO_EXPORT Mapper : public Module
{
  friend class MapperGraph;
  friend class ScanMatcher;

public:
  /**
   * Default constructor
   */
  Mapper();

  /**
   * Constructor a mapper with a name
   * @param rName mapper name
   */
  explicit Mapper(const std::string & rName);

  /**
   * Destructor
   */
  virtual ~Mapper();

public:
  /**
   * Allocate memory needed for mapping
   * @param rangeThreshold
   */
  void Initialize(kt_double rangeThreshold);

  /**
   * Save map to file
   * @param filename
   */
  void SaveToFile(const std::string & filename);

  /**
   * Load map from file
   * @param filename
   */
  void LoadFromFile(const std::string & filename);

  /**
   * Resets the mapper.
   * Deallocate memory allocated in Initialize()
   */
  virtual void Reset();

  /**
   * Process a localized range scan for incorporation into the map.  The scan must
   * be identified with a range finder device.  Once added to a map, the corrected pose information in the
   * localized scan will be updated to the correct pose as determined by the mapper.
   *
   * @param pScan A localized range scan that has pose information associated directly with the scan data.  The pose
   * is that of the range device originating the scan.  Note that the mapper will set corrected pose
   * information in the scan object.
   *
   * @return true if the scan was added successfully, false otherwise
   */
  virtual kt_bool Process(LocalizedRangeScan * pScan, Matrix3 * covariance = nullptr);

  /**
   * Process an Object
   */
  virtual kt_bool Process(Object * pObject);

  // processors
  kt_bool ProcessAtDock(LocalizedRangeScan * pScan, Matrix3 * covariance = nullptr);
  kt_bool ProcessAgainstNode(LocalizedRangeScan * pScan, const int & nodeId, Matrix3 * covariance = nullptr);
  kt_bool ProcessAgainstNodesNearBy(LocalizedRangeScan * pScan, kt_bool addScanToLocalizationBuffer = false, Matrix3 * covariance = nullptr);
  kt_bool ProcessLocalization(LocalizedRangeScan * pScan, Matrix3 * covariance = nullptr);

  /**
   * The corrected pose a new scan of pScan's sensor is predicted at, from its odometric pose:
   * from the prediction anchor while it is valid (SetPredictionAnchor), otherwise from the last
   * scan's odometric-to-corrected transform. pScan's own corrected pose without a last scan.
   */
  Pose2 PredictCorrectedPose(const LocalizedRangeScan * pScan);

  /**
   * Matches pScan against the running scans as Process does, from PredictCorrectedPose, but adds
   * it to nothing: not the graph, the scan buffer, the running scans or the last scan. Sets its
   * corrected pose to the match. Returns the match response, or a negative value when there is
   * nothing to match (invalid scan, no scan processed yet, or scan matching off).
   * For slam_toolbox's stationary correction: keeps map->odom up to date while standing still.
   */
  kt_double MatchOnly(LocalizedRangeScan * pScan, Matrix3 * covariance = nullptr);

  /**
   * As MatchOnly, but against rScans instead of the running scans: for slam_toolbox's keyframe
   * corrections, which match against the nearest scans of the graph wherever they are.
   */
  kt_double MatchAgainst(
    LocalizedRangeScan * pScan, const LocalizedRangeScanVector & rScans,
    Matrix3 * covariance = nullptr);

  /**
   * Replaces the running scans of a sensor, the reference the next scan added is matched and
   * linked against. After keyframe corrections without adding scans, the last scans added may
   * be far behind; the nearest scans of the graph take their place.
   */
  void SetRunningScans(const Name & rSensorName, const LocalizedRangeScanVector & rScans);

  /**
   * Makes new scans of this sensor predict from the pair (odometric, corrected) instead of the
   * last scan, so a correction from MatchOnly carries over to the next scan added. Valid while
   * the last scan is the one it was set on, with the same corrected pose: a new scan, a graph
   * optimization that moves it, or a reset drops it. Not serialized. rTime is the anchoring
   * scan's time: the sequential heading gate measures from it while the anchor is valid.
   */
  void SetPredictionAnchor(
    const Name & rSensorName, const Pose2 & rOdometric, const Pose2 & rCorrected,
    kt_double time);
  kt_bool RemoveNodeFromGraph(Vertex<LocalizedRangeScan> *);
  void AddScanToLocalizationBuffer(LocalizedRangeScan * pScan, Vertex<LocalizedRangeScan> * scan_vertex);
  void ClearLocalizationBuffer();

  /**
   * Returns all processed scans added to the mapper.
   * NOTE: The returned scans have their corrected pose updated.
   * @return list of scans received and processed by the mapper. If no scans have been processed,
   * return an empty list.
   */
  virtual const LocalizedRangeScanVector GetAllProcessedScans() const;

  /**
   * Add a listener to mapper
   * @param pListener
   */
  void AddListener(MapperListener * pListener);

  /**
   * Remove a listener to mapper
   * @param pListener
   */
  void RemoveListener(MapperListener * pListener);

  /**
   * Set scan optimizer used by mapper when closing the loop
   * @param pSolver
   */
  void SetScanSolver(ScanSolver * pSolver);

  /**
   * Gets scan optimizer used by mapper when closing the loop
   * @return pSolver
   */
  ScanSolver * getScanSolver();

  /**
   * Get scan link graph
   * @return graph
   */
  virtual MapperGraph * GetGraph() const;

  /**
   * Feed the solver's sensor extrinsic estimates back into the lasers' offsets and mark the
   * sensors' scans dirty (their cached points depend on it). Part of CorrectPoses; also after
   * ScanSolver::SetSensorOffsetCorrection, possibly before the first scan.
   */
  void ApplySensorOffsetCorrections();

  /**
   * Gets the sequential scan matcher
   * @return sequential scan matcher
   */
  virtual ScanMatcher * GetSequentialScanMatcher() const;

  /**
   * Gets the loop scan matcher
   * @return loop scan matcher
   */
  virtual ScanMatcher * GetLoopScanMatcher() const;

  /**
   * Gets the device manager
   * @return device manager
   */
  inline MapperSensorManager * GetMapperSensorManager() const
  {
    return m_pMapperSensorManager;
  }

  /**
   * Tries to close a loop using the given scan with the scans from the given sensor
   * @param pScan
   * @param rSensorName
   */
  inline kt_bool TryCloseLoop(LocalizedRangeScan * pScan, const Name & rSensorName)
  {
    return m_pGraph->TryCloseLoop(pScan, rSensorName);
  }

  inline void CorrectPoses()
  {
    m_pGraph->CorrectPoses();
  }

  const LocalizationScanVertices& GetLocalizationVertices()
  {
    return m_LocalizationScanVertices;
  }

  /**
   * Test if pose/time deltas meet the minimum travel thresholds (time interval,
   * heading change, or distance) configured on this mapper. Usable without a
   * full LocalizedRangeScan; this is the single implementation shared by
   * Process()/ProcessAgainstNodesNearBy() and external callers (e.g. the ROS
   * wrapper's pre-filter).
   * @param pose pose to be checked
   * @param lastPose last pose added to mapper
   * @param timeInterval time elapsed between pose and lastPose
   * @return true if the thresholds are met or exceeded
   */
  kt_bool HasMovedEnough(const Pose2 & pose, const Pose2 & lastPose, kt_double timeInterval) const;

protected:
  void InitializeParameters();

  /**
   * Test if the scan is "sufficiently far" from the last scan added.
   * @param pScan scan to be checked
   * @param pLastScan last scan added to mapper
   * @return true if the scan is "sufficiently far" from the last scan added or
   * the scan is the first scan to be added
   */
  kt_bool HasMovedEnough(LocalizedRangeScan * pScan, LocalizedRangeScan * pLastScan) const;

public:
  /////////////////////////////////////////////
  // fire information for listeners!!

  /**
   * Fire a general message to listeners
   * @param rInfo
   */
  void FireInfo(const std::string & rInfo) const;

  /**
   * Fire a debug message to listeners
   * @param rInfo
   */
  void FireDebug(const std::string & rInfo) const;

  /**
   * Fire a message upon checking for loop closure to listeners
   * @param rInfo
   */
  void FireLoopClosureCheck(const std::string & rInfo) const;

  /**
   * Fire a message before loop closure to listeners
   * @param rInfo
   */
  void FireBeginLoopClosure(const std::string & rInfo) const;

  /**
   * Fire a message after loop closure to listeners
   * @param rInfo
   */
  void FireEndLoopClosure(const std::string & rInfo) const;

  // FireRunningScansUpdated

  // FireCovarianceCalculated

  // FireLoopClosureChain

private:
  /**
   * Restrict the copy constructor
   */
  Mapper(const Mapper &);

  /**
   * Restrict the assignment operator
   */
  const Mapper & operator=(const Mapper &);

public:
  void SetUseScanMatching(kt_bool val) {m_pUseScanMatching->SetValue(val);}

protected:
  kt_bool m_Initialized;
  kt_bool m_Deserialized;

  ScanMatcher * m_pSequentialScanMatcher;

  MapperSensorManager * m_pMapperSensorManager;

  MapperGraph * m_pGraph;
  ScanSolver * m_pScanOptimizer;
  LocalizationScanVertices m_LocalizationScanVertices;

  // SetPredictionAnchor, per sensor name.
  struct PredictionAnchor
  {
    kt_int32s lastScanId;
    Pose2 lastScanCorrected;  // the last scan's corrected pose when set
    Pose2 odometric;
    Pose2 corrected;
    kt_double time;  // the anchoring scan's time
  };
  // The valid anchor for pScan's sensor (see PredictCorrectedPose), or nullptr.
  const PredictionAnchor * ValidPredictionAnchor(const LocalizedRangeScan * pScan) const;
  std::map<std::string, PredictionAnchor> m_PredictionAnchors;
  // SetRunningScans replaced the running scans since the last scan was added: the next one is
  // not linked to the previous scan (MapperGraph::AddEdges). Not serialized.
  kt_bool m_RunningScansReplaced = false;

  // setParamSequentialHeadingGate
  struct SequentialHeadingGate
  {
    kt_bool enabled{false};
    kt_double floor{0.0};      // rad
    kt_double perRadian{0.0};
    kt_double driftRate{0.0};  // rad/s
  };
  SequentialHeadingGate m_SequentialHeadingGate;
  kt_int32u m_SequentialHeadingRejections{0};


  std::vector<MapperListener *> m_Listeners;

  /**
   * When set to true, the mapper will use a scan matching algorithm. In most real-world situations
   * this should be set to true so that the mapper algorithm can correct for noise and errors in
   * odometry and scan data. In some simulator environments where the simulated scan and odometry
   * data are very accurate, the scan matching algorithm can produce worse results. In those cases
   * set this to false to improve results.
   * Default value is true.
   */
  Parameter<kt_bool> * m_pUseScanMatching;

  /**
   * Default value is true.
   */
  Parameter<kt_bool> * m_pUseScanBarycenter;

  /**
   * Sets the minimum time between scans. If a new scan's time stamp is
   * longer than MinimumTimeInterval from the previously processed scan,
   * the mapper will use the data from the new scan. Otherwise, it will
   * discard the new scan if it also does not meet the minimum travel
   * distance and heading requirements. For performance reasons, it is
   * generally it is a good idea to only process scans if a reasonable
   * amount of time has passed. This parameter is particularly useful
   * when there is a need to process scans while the robot is stationary.
   * Default value is 3600 (seconds), effectively disabling this parameter.
   */
  Parameter<kt_double> * m_pMinimumTimeInterval;

  /**
   * Sets the minimum travel between scans.  If a new scan's position is more than minimumTravelDistance
   * from the previous scan, the mapper will use the data from the new scan. Otherwise, it will discard the
   * new scan if it also does not meet the minimum change in heading requirement.
   * For performance reasons, generally it is a good idea to only process scans if the robot
   * has moved a reasonable amount.
   * Default value is 0.2 (meters).
   */
  Parameter<kt_double> * m_pMinimumTravelDistance;

  /**
   * Sets the minimum heading change between scans. If a new scan's heading is more than minimumTravelHeading
   * from the previous scan, the mapper will use the data from the new scan.  Otherwise, it will discard the
   * new scan if it also does not meet the minimum travel distance requirement.
   * For performance reasons, generally it is a good idea to only process scans if the robot
   * has moved a reasonable amount.
   * Default value is 10 degrees.
   */
  Parameter<kt_double> * m_pMinimumTravelHeading;

  /**
   * Scan buffer size is the length of the scan chain stored for scan matching.
   * "scanBufferSize" should be set to approximately "scanBufferMaximumScanDistance" / "minimumTravelDistance".
   * The idea is to get an area approximately 20 meters long for scan matching.
   * For example, if we add scans every minimumTravelDistance == 0.3 meters, then "scanBufferSize"
   * should be 20 / 0.3 = 67.)
   * Default value is 67.
   */
  Parameter<kt_int32u> * m_pScanBufferSize;

  /**
   * Scan buffer maximum scan distance is the maximum distance between the first and last scans
   * in the scan chain stored for matching.
   * Default value is 20.0.
   */
  Parameter<kt_double> * m_pScanBufferMaximumScanDistance;

  /**
   * Scans are linked only if the correlation response value is greater than this value.
   * Default value is 0.4
   */
  Parameter<kt_double> * m_pLinkMatchMinimumResponseFine;

  /**
   * Maximum distance between linked scans.  Scans that are farther apart will not be linked
   * regardless of the correlation response value.
   * Default value is 6.0 meters.
   */
  Parameter<kt_double> * m_pLinkScanMaximumDistance;

  /**
   * Enable/disable loop closure.
   * Default is enabled.
   */
  Parameter<kt_bool> * m_pDoLoopClosing;

  /**
   * Scans less than this distance from the current position will be considered for a match
   * in loop closure.
   * Default value is 4.0 meters.
   */
  Parameter<kt_double> * m_pLoopSearchMaximumDistance;

  /**
   * When the loop closure detection finds a candidate it must be part of a large
   * set of linked scans. If the chain of scans is less than this value we do not attempt
   * to close the loop.
   * Default value is 10.
   */
  Parameter<kt_int32u> * m_pLoopMatchMinimumChainSize;

  /**
   * Enable/disable periodically re-solving the whole pose graph every
   * m_pPeriodicSolveIntervalNodes nodes, independent of loop closure.
   * Default is disabled.
   */
  Parameter<kt_bool> * m_pEnablePeriodicPoseGraphSolve;

  /**
   * Number of nodes added between periodic pose graph solves, when enabled.
   * Default value is 20.
   */
  Parameter<kt_int32u> * m_pPeriodicSolveIntervalNodes;

  /**
   * The co-variance values for a possible loop closure have to be less than this value
   * to consider a viable solution. This applies to the coarse search.
   * Default value is 0.16.
   */
  Parameter<kt_double> * m_pLoopMatchMaximumVarianceCoarse;

  /**
   * If response is larger then this, then initiate loop closure search at the coarse resolution.
   * Default value is 0.7.
   */
  Parameter<kt_double> * m_pLoopMatchMinimumResponseCoarse;

  /**
   * If response is larger then this, then initiate loop closure search at the fine resolution.
   * Default value is 0.7.
   */
  Parameter<kt_double> * m_pLoopMatchMinimumResponseFine;

  //////////////////////////////////////////////////////////////////////////////
  //    CorrelationParameters correlationParameters;

  /**
   * The size of the search grid used by the matcher.
   * Default value is 0.3 meters which tells the matcher to use a 30cm x 30cm grid.
   */
  Parameter<kt_double> * m_pCorrelationSearchSpaceDimension;

  /**
   * The resolution (size of a grid cell) of the correlation grid.
   * Default value is 0.01 meters.
   */
  Parameter<kt_double> * m_pCorrelationSearchSpaceResolution;

  /**
   * The point readings are smeared by this value in X and Y to create a smoother response.
   * Default value is 0.03 meters.
   */
  Parameter<kt_double> * m_pCorrelationSearchSpaceSmearDeviation;


  //////////////////////////////////////////////////////////////////////////////
  //    CorrelationParameters loopCorrelationParameters;

  /**
   * The size of the search grid used by the matcher.
   * Default value is 0.3 meters which tells the matcher to use a 30cm x 30cm grid.
   */
  Parameter<kt_double> * m_pLoopSearchSpaceDimension;

  /**
   * The resolution (size of a grid cell) of the correlation grid.
   * Default value is 0.01 meters.
   */
  Parameter<kt_double> * m_pLoopSearchSpaceResolution;

  /**
   * The point readings are smeared by this value in X and Y to create a smoother response.
   * Default value is 0.03 meters.
   */
  Parameter<kt_double> * m_pLoopSearchSpaceSmearDeviation;

  //////////////////////////////////////////////////////////////////////////////
  // ScanMatcherParameters;

  // Variance of penalty for deviating from odometry when scan-matching.
  // The penalty is a multiplier (less than 1.0) is a function of the
  // delta of the scan position being tested and the odometric pose
  Parameter<kt_double> * m_pDistanceVariancePenalty;
  Parameter<kt_double> * m_pAngleVariancePenalty;

  // The range of angles to search during a coarse search and a finer search
  Parameter<kt_double> * m_pFineSearchAngleOffset;
  Parameter<kt_double> * m_pCoarseSearchAngleOffset;

  // Resolution of angles to search during a coarse search
  Parameter<kt_double> * m_pCoarseAngleResolution;

  // Minimum value of the penalty multiplier so scores do not
  // become too small
  Parameter<kt_double> * m_pMinimumAnglePenalty;
  Parameter<kt_double> * m_pMinimumDistancePenalty;

  // whether to increase the search space if no good matches are initially found
  Parameter<kt_bool> * m_pUseResponseExpansion;

  // Number of beams that must pass through a cell before it will be considered to be occupied 
  // or unoccupied.  This prevents stray beams from messing up the map. 
  Parameter<kt_int32u> * m_pMinPassThrough;

  // Minimum ratio of beams hitting cell to beams passing through cell to be marked as occupied
  Parameter<kt_double> * m_pOccupancyThreshold;

  // Reflector-aided sequential matching (REFLECTOR_SLAM.md §5). Not serialized, like the two
  // parameters above: slam_toolbox applies its ROS parameters again after loading a map.
  // Match on the scans' reflector points too.
  Parameter<kt_bool> * m_pUseReflectors;
  // Match on the geometry; false matches on reflectors only (needs UseReflectors).
  Parameter<kt_bool> * m_pUseGeometry;
  // Weight w of the reflector response against the geometry response.
  Parameter<kt_double> * m_pReflectorWeight;
  // Smear deviation of the reflector correlation grid (m).
  Parameter<kt_double> * m_pReflectorSmearDeviation;
  // Cap K on the summed reflector hits: R_refl = min(S, K) / K.
  Parameter<kt_double> * m_pReflectorResponseCap;
  // Fuse separate geometry and reflector estimates by their covariances instead of adding the
  // scores (REFLECTOR_SLAM.md §5.5).
  Parameter<kt_bool> * m_pReflectorInformationFusion;
  // Relative response window rho for the response-surface covariances: poses scoring at least
  // rho times the best.
  Parameter<kt_double> * m_pReflectorCovarianceWindow;
  // chi^2 (3 DOF) bound on the disagreement of the two estimates; 0 disables the gate.
  Parameter<kt_double> * m_pReflectorConsistencyGateChi2;
  // Whether the reflector estimate informs heading in information fusion; false keeps heading
  // from geometry (walls) and lets reflectors fix position only.
  Parameter<kt_bool> * m_pReflectorFuseHeading;
  // Whether loop closure (coarse loop matcher and fine match) uses the reflectors too.
  Parameter<kt_bool> * m_pReflectorsInLoopClosure;
  // Not serialized. The coarse stage only tries headings coarse_angle_resolution apart, and at
  // a slightly wrong heading it picks a position shifted to compensate, which the fine stage's
  // one cell cannot undo. When the fine stage turns the heading, the position is searched again
  // at the new heading within this half-width (m); 0 is off (stock).
  Parameter<kt_double> * m_pFineResearchOffset;
  // The re-search's shift is kept only along axes whose coarse positional stddev (m) is within
  // this: along a corridor the score is flat and the shift would be a random walk.
  Parameter<kt_double> * m_pFineResearchMaxStddev;
  // Loop closure in a featureless corridor (REFLECTOR_SLAM.md §5.9), not serialized:
  // L1: the loop matcher's coarse covariance from the relative-window 3x3 moments.
  Parameter<kt_bool> * m_pLoopMatchRelativeCovariance;
  // L2: closure edge covariance = fine + coarse (keeps the coarse search's ambiguity) ...
  Parameter<kt_bool> * m_pLoopClosureCoarseCovariance;
  // ... and whether an accepted closure moves the scan before the solve (stock: true).
  Parameter<kt_bool> * m_pLoopClosureMoveScan;
  // L10: accept a coarse match that is a ridge (uncertain along one direction only) as an edge
  // that constrains heading and position across the ridge, instead of rejecting it.
  Parameter<kt_bool> * m_pLoopClosureRidgeEdges;
  // L11: a ridge whose response still has one clear peak along it keeps that peak's position
  // and width instead (minimum contrast, uniqueness ratio over the runner-up, maximum offset
  // from the search centre).
  Parameter<kt_bool> * m_pLoopClosureRidgePeaks;
  Parameter<kt_double> * m_pLoopClosureRidgePeakMinContrast;
  Parameter<kt_double> * m_pLoopClosureRidgePeakUniqueness;
  Parameter<kt_double> * m_pLoopClosureRidgePeakMaxOffset;
  // L6: match near chains like loop closures (MatchChainGated).
  Parameter<kt_bool> * m_pNearChainGated;
  Parameter<kt_int32u> * m_pLinkChainScans;
  // L14: spread a chain match's LinkChainScans edges over +-this path length (m) of the chain;
  // 0: the closest scans.
  Parameter<kt_double> * m_pLinkChainSpreadDistance;
  Parameter<kt_double> * m_pNearChainMinimumResponseCoarse;
  // L12: skip a near chain matched and accepted less than this path length ago (m); 0: never.
  Parameter<kt_double> * m_pNearChainRelinkDistance;
  // L12: match at most this many near chains per scan, longest unattempted first; 0: no cap.
  Parameter<kt_int32u> * m_pNearChainMaxPerScan;
  // Near scan sets instead of chains (MapperGraph::LinkNearScanSet, TryCloseLoopScanSet), the
  // number of nearest scans a set holds, and the fewest earlier scans worth a near link.
  Parameter<kt_bool> * m_pNearScanSets;
  Parameter<kt_int32u> * m_pNearScanSetSize;
  Parameter<kt_int32u> * m_pNearScanSetMinimumSize;
  // The fewest scans a loop closure against a near scan set needs (TryCloseLoopScanSet).
  Parameter<kt_int32u> * m_pLoopScanSetMinimumSize;
  // Stage 6 (REFLECTOR_SLAM.md 5.10): odometry prior.
  Parameter<kt_bool> * m_pOdometryPriorFusion;
  Parameter<kt_double> * m_pOdometryPriorStddevXyPerMeter;
  Parameter<kt_double> * m_pOdometryPriorStddevXyMin;
  Parameter<kt_double> * m_pOdometryPriorStddevYawPerRadian;
  Parameter<kt_double> * m_pOdometryPriorStddevYawPerMeter;
  Parameter<kt_double> * m_pOdometryPriorStddevYawMin;
  Parameter<kt_double> * m_pOdometryPriorGateChi2;
  Parameter<kt_bool> * m_pOdometryPriorFuseHeading;
  Parameter<kt_double> * m_pOdometryPriorStddevCrossPerMeter;
  // L4: consistency gate against the current graph; 0 disables it.
  Parameter<kt_double> * m_pLoopClosureGateChi2;
  Parameter<kt_double> * m_pLoopClosureGateDriftXY;   // m per m of path
  Parameter<kt_double> * m_pLoopClosureGateDriftYaw;  // rad per m of path

  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
    std::cout << "Mapper <- Module\n";
    ar & BOOST_SERIALIZATION_BASE_OBJECT_NVP(Module);
    ar & BOOST_SERIALIZATION_NVP(m_Initialized);
    std::cout << "Mapper <- m_pSequentialScanMatcher\n";
    ar & BOOST_SERIALIZATION_NVP(m_pSequentialScanMatcher);
    std::cout << "Mapper <- m_pGraph\n";
    ar & BOOST_SERIALIZATION_NVP(m_pGraph);
    std::cout << "Mapper <- m_pMapperSensorManager\n";
    ar & BOOST_SERIALIZATION_NVP(m_pMapperSensorManager);
    std::cout << "Mapper <- m_Listeners\n";
    ar & BOOST_SERIALIZATION_NVP(m_Listeners);
    ar & BOOST_SERIALIZATION_NVP(m_pUseScanMatching);
    ar & BOOST_SERIALIZATION_NVP(m_pUseScanBarycenter);
    ar & BOOST_SERIALIZATION_NVP(m_pMinimumTimeInterval);
    ar & BOOST_SERIALIZATION_NVP(m_pMinimumTravelDistance);
    ar & BOOST_SERIALIZATION_NVP(m_pMinimumTravelHeading);
    ar & BOOST_SERIALIZATION_NVP(m_pScanBufferSize);
    ar & BOOST_SERIALIZATION_NVP(m_pScanBufferMaximumScanDistance);
    ar & BOOST_SERIALIZATION_NVP(m_pLinkMatchMinimumResponseFine);
    ar & BOOST_SERIALIZATION_NVP(m_pLinkScanMaximumDistance);
    ar & BOOST_SERIALIZATION_NVP(m_pDoLoopClosing);
    ar & BOOST_SERIALIZATION_NVP(m_pLoopSearchMaximumDistance);
    ar & BOOST_SERIALIZATION_NVP(m_pLoopMatchMinimumChainSize);
    ar & BOOST_SERIALIZATION_NVP(m_pLoopMatchMaximumVarianceCoarse);
    ar & BOOST_SERIALIZATION_NVP(m_pLoopMatchMinimumResponseCoarse);
    ar & BOOST_SERIALIZATION_NVP(m_pLoopMatchMinimumResponseFine);
    ar & BOOST_SERIALIZATION_NVP(m_pCorrelationSearchSpaceDimension);
    ar & BOOST_SERIALIZATION_NVP(m_pCorrelationSearchSpaceResolution);
    ar & BOOST_SERIALIZATION_NVP(m_pCorrelationSearchSpaceSmearDeviation);
    ar & BOOST_SERIALIZATION_NVP(m_pLoopSearchSpaceDimension);
    ar & BOOST_SERIALIZATION_NVP(m_pLoopSearchSpaceResolution);
    ar & BOOST_SERIALIZATION_NVP(m_pLoopSearchSpaceSmearDeviation);
    ar & BOOST_SERIALIZATION_NVP(m_pDistanceVariancePenalty);
    ar & BOOST_SERIALIZATION_NVP(m_pAngleVariancePenalty);
    ar & BOOST_SERIALIZATION_NVP(m_pFineSearchAngleOffset);
    ar & BOOST_SERIALIZATION_NVP(m_pCoarseSearchAngleOffset);
    ar & BOOST_SERIALIZATION_NVP(m_pCoarseAngleResolution);
    ar & BOOST_SERIALIZATION_NVP(m_pMinimumAnglePenalty);
    ar & BOOST_SERIALIZATION_NVP(m_pMinimumDistancePenalty);
    ar & BOOST_SERIALIZATION_NVP(m_pUseResponseExpansion);
// NOTE: the following two lines are commented out to avoid breaking the serialization of already existing maps
//    ar & BOOST_SERIALIZATION_NVP(m_pMinPassThrough); 
//    ar & BOOST_SERIALIZATION_NVP(m_pOccupancyThreshold);
    std::cout << "**Finished serializing Mapper**\n";
  }

public:
  /* Abstract methods for parameter setters and getters */

  /* Getters */
  // General Parameters
  bool getParamUseScanMatching();
  bool getParamUseScanBarycenter();
  double getParamMinimumTimeInterval();
  double getParamMinimumTravelDistance();
  double getParamMinimumTravelHeading();
  int getParamScanBufferSize();
  double getParamScanBufferMaximumScanDistance();
  double getParamLinkMatchMinimumResponseFine();
  double getParamLinkScanMaximumDistance();
  double getParamLoopSearchMaximumDistance();
  bool getParamDoLoopClosing();
  int getParamLoopMatchMinimumChainSize();
  bool getParamEnablePeriodicPoseGraphSolve();
  int getParamPeriodicSolveIntervalNodes();
  double getParamLoopMatchMaximumVarianceCoarse();
  double getParamLoopMatchMinimumResponseCoarse();
  double getParamLoopMatchMinimumResponseFine();

  // Correlation Parameters - Correlation Parameters
  double getParamCorrelationSearchSpaceDimension();
  double getParamCorrelationSearchSpaceResolution();
  double getParamCorrelationSearchSpaceSmearDeviation();

  // Correlation Parameters - Loop Closure Parameters
  double getParamLoopSearchSpaceDimension();
  double getParamLoopSearchSpaceResolution();
  double getParamLoopSearchSpaceSmearDeviation();

  // Scan Matcher Parameters
  double getParamDistanceVariancePenalty();
  double getParamAngleVariancePenalty();
  double getParamFineSearchAngleOffset();
  double getParamCoarseSearchAngleOffset();
  double getParamCoarseAngleResolution();
  double getParamMinimumAnglePenalty();
  double getParamMinimumDistancePenalty();
  bool getParamUseResponseExpansion();
  int getParamMinPassThrough();
  double getParamOccupancyThreshold();
  bool getParamUseReflectors();
  bool getParamUseGeometry();
  double getParamReflectorWeight();
  double getParamReflectorSmearDeviation();
  double getParamReflectorResponseCap();
  bool getParamReflectorInformationFusion();
  double getParamReflectorCovarianceWindow();
  double getParamReflectorConsistencyGateChi2();
  bool getParamReflectorFuseHeading();
  bool getParamReflectorsInLoopClosure();
  double getParamFineResearchOffset();
  double getParamFineResearchMaxStddev();
  bool getParamLoopMatchRelativeCovariance();
  bool getParamLoopClosureCoarseCovariance();
  bool getParamLoopClosureMoveScan();
  bool getParamLoopClosureRidgeEdges();
  bool getParamLoopClosureRidgePeaks();
  double getParamLoopClosureRidgePeakMinContrast();
  double getParamLoopClosureRidgePeakUniqueness();
  double getParamLoopClosureRidgePeakMaxOffset();
  bool getParamNearChainGated();
  double getParamNearChainRelinkDistance();
  int getParamNearChainMaxPerScan();
  bool getParamNearScanSets();
  int getParamNearScanSetSize();
  int getParamNearScanSetMinimumSize();
  int getParamLoopScanSetMinimumSize();
  double getParamLoopClosureGateChi2();
  double getParamLoopClosureGateDriftXY();
  double getParamLoopClosureGateDriftYaw();

  /* Setters */
  // General Parameters
  void setParamUseScanMatching(bool b);
  void setParamUseScanBarycenter(bool b);
  void setParamMinimumTimeInterval(double d);
  void setParamMinimumTravelDistance(double d);
  void setParamMinimumTravelHeading(double d);
  void setParamScanBufferSize(int i);
  void setParamScanBufferMaximumScanDistance(double d);
  void setParamLinkMatchMinimumResponseFine(double d);
  void setParamLinkScanMaximumDistance(double d);
  void setParamLoopSearchMaximumDistance(double d);
  void setParamDoLoopClosing(bool b);
  void setParamLoopMatchMinimumChainSize(int i);
  void setParamEnablePeriodicPoseGraphSolve(bool b);
  void setParamPeriodicSolveIntervalNodes(int i);
  void setParamLoopMatchMaximumVarianceCoarse(double d);
  void setParamLoopMatchMinimumResponseCoarse(double d);
  void setParamLoopMatchMinimumResponseFine(double d);

  // Correlation Parameters - Correlation Parameters
  void setParamCorrelationSearchSpaceDimension(double d);
  void setParamCorrelationSearchSpaceResolution(double d);
  void setParamCorrelationSearchSpaceSmearDeviation(double d);

  // Correlation Parameters - Loop Closure Parameters
  void setParamLoopSearchSpaceDimension(double d);
  void setParamLoopSearchSpaceResolution(double d);
  void setParamLoopSearchSpaceSmearDeviation(double d);

  // Scan Matcher Parameters
  void setParamDistanceVariancePenalty(double d);
  void setParamAngleVariancePenalty(double d);
  void setParamFineSearchAngleOffset(double d);
  void setParamCoarseSearchAngleOffset(double d);
  void setParamCoarseAngleResolution(double d);
  void setParamMinimumAnglePenalty(double d);
  void setParamMinimumDistancePenalty(double d);
  void setParamUseResponseExpansion(bool b);
  void setParamMinPassThrough(int i);
  void setParamOccupancyThreshold(double d);
  void setParamUseReflectors(bool b);
  void setParamUseGeometry(bool b);
  void setParamReflectorWeight(double d);
  void setParamReflectorSmearDeviation(double d);
  void setParamReflectorResponseCap(double d);
  void setParamReflectorInformationFusion(bool b);
  void setParamReflectorCovarianceWindow(double d);
  void setParamReflectorConsistencyGateChi2(double d);
  void setParamReflectorFuseHeading(bool b);
  void setParamReflectorsInLoopClosure(bool b);
  void setParamFineResearchOffset(double d);
  void setParamFineResearchMaxStddev(double d);
  void setParamLoopMatchRelativeCovariance(bool b);
  void setParamLoopClosureCoarseCovariance(bool b);
  void setParamLoopClosureMoveScan(bool b);
  void setParamLoopClosureRidgeEdges(bool b);
  void setParamLoopClosureRidgePeaks(bool b);
  void setParamLoopClosureRidgePeakMinContrast(double d);
  void setParamLoopClosureRidgePeakUniqueness(double d);
  void setParamLoopClosureRidgePeakMaxOffset(double d);
  void setParamNearChainGated(bool b);
  void setParamNearChainRelinkDistance(double d);
  void setParamNearChainMaxPerScan(int n);
  void setParamNearScanSets(bool b);
  void setParamNearScanSetSize(int n);
  void setParamNearScanSetMinimumSize(int n);
  void setParamLoopScanSetMinimumSize(int n);
  void setParamLinkChainScans(int n);
  void setParamLinkChainSpreadDistance(double d);
  void setParamNearChainMinimumResponseCoarse(double v);
  void setParamOdometryPriorFusion(bool v);
  void setParamOdometryPriorStddevXyPerMeter(double v);
  void setParamOdometryPriorStddevXyMin(double v);
  void setParamOdometryPriorStddevYawPerRadian(double v);
  void setParamOdometryPriorStddevYawPerMeter(double v);
  void setParamOdometryPriorStddevYawMin(double v);
  void setParamOdometryPriorGateChi2(double v);
  // Sequential heading gate: Process does not add a scan whose match turns the heading from the
  // odometric prediction by more than odometry can be off by since the last scan: floor, plus
  // perRadian of the odometric turn, plus driftRate (rad/s) times the time since. Such a match
  // is a weak scan matched wrongly (an open view during a spin); the next scan tries again, and
  // the limit grows with time, so a real large error is still taken. Not serialized.
  void setParamSequentialHeadingGate(
    bool enabled, double floor, double perRadian, double driftRate);
  kt_int32u GetSequentialHeadingRejections() const {return m_SequentialHeadingRejections;}
  void setParamOdometryPriorFuseHeading(bool v);
  void setParamOdometryPriorStddevCrossPerMeter(double v);
  void setParamLoopClosureGateChi2(double d);
  void setParamLoopClosureGateDriftXY(double d);
  void setParamLoopClosureGateDriftYaw(double d);
};
BOOST_SERIALIZATION_ASSUME_ABSTRACT(Mapper)
}  // namespace karto

#endif  // KARTO_SDK__MAPPER_H_
