/*****************************************************************************
 *                - Copyright (C) 2020-Present InfinyTech3D -                *
 *                                                                           *
 * This file is part of the Tearing plugin for the SOFA framework.           *
 *                                                                           *
 * This file is dual-licensed:                                               *
 *                                                                           *
 * 1) Commercial License:                                                    *
 *      This file may be used under the terms of a valid commercial license  *
 *      agreement provided wih the software by InfinyTech3D.                 *
 *                                                                           *
 * 2) GNU General Public License (GPLv3) Usage                               *
 *      Alternatively, this file may be used under the terms of the          *
 *      GNU General Public License version 3 as published by the             *
 *      Free Software Foundation: https://www.gnu.org/licenses/gpl-3.0.html  *
 *                                                                           *
 * Contact: contact@infinytech3d.com                                         *
 * Further information: https://infinytech3d.com                             *
 ****************************************************************************/
#pragma once

#include <Tearing/config.h>
#include <sofa/component/statecontainer/MechanicalObject.h>
#include <sofa/component/topology/container/dynamic/TriangleSetTopologyContainer.h>
#include <sofa/component/topology/container/dynamic/TriangleSetTopologyModifier.h>
#include <sofa/component/topology/container/dynamic/TriangleSetGeometryAlgorithms.h>
#include <sofa/component/topology/container/dynamic/TriangleSubdividers.h>
#include <sofa/core/behavior/BaseController.h>

namespace sofa::component
{

using sofa::type::Vec3;
using namespace sofa::component::topology::container::dynamic;

/**
* The TriangleCuttingController
*/
template <class DataTypes>
class TEARING_API TriangleCuttingController : public core::behavior::BaseController
{
public:
    SOFA_CLASS(SOFA_TEMPLATE(TriangleCuttingController, DataTypes), sofa::core::behavior::BaseController);

    using Coord = typename DataTypes::Coord;
    using VecCoord = typename DataTypes::VecCoord;
    using Real = typename DataTypes::Real;

    using Triangle = TriangleSetTopologyContainer::Triangle;
    using SeqTriangles = TriangleSetTopologyContainer::SeqTriangles;    

    TriangleCuttingController();
    ~TriangleCuttingController() override;

    void init() override;
    void handleEvent(sofa::core::objectmodel::Event* event) override;

    void draw(const core::visual::VisualParams* vparams) override;

protected:
    void doTest();

    void test_subdivider_1Node(const TriangleID triId, const Triangle& theTri, sofa::Size& nbrPoints);
    
    void test_subdivider_1Edge(const TriangleID triId, const Triangle& theTri, const sofa::type::fixed_array<EdgeID, 3>& edgesInTri, sofa::Size& nbrPoints);
    void test_subdivider_2Edge(const TriangleID triId, const Triangle& theTri, sofa::Size& nbrPoints);
    
    void test_subdivider_3Edge(const TriangleID triId, const Triangle& theTri, sofa::Size& nbrPoints);

    void test_subdivider_2Node(const TriangleID triId, const Triangle& theTri, sofa::Size& nbrPoints);

    void computeNeighboorhoodTable(const sofa::type::vector<TriangleID>& firstLayer);

    void processSubdividers();

    void processCut();
    /// Point of triangle @param triId at the same barycentric coordinates as @param restPoint in rest position
    Vec3 restToCurrentPosition(TriangleID triId, const Vec3& restPoint) const;
    void clearBuffers();

public:
    Data <int> d_methodToTest;
    Data < sofa::type::vector< TriangleID > > d_triangleIds;
    Data < unsigned int > d_triAID;
    Data < unsigned int > d_triBID;

    /// Bool to perform a cut at the end of the current timestep, reset after the cut
    Data <bool> d_performCut;

    Data <Vec3> d_cutPointA; ///< First plan point position
    Data <Vec3> d_cutPointB; ///< Second plan point position
    Data <Vec3> d_cutDirection; ///< Plan 3d direction in space

    /// Bool to draw cut plan and intersection
    Data <bool> d_drawDebugCut;
    /// Radius of the spheres drawn at the cut path points
    Data <SReal> d_drawPathPointRadius;

    /// Snapping thresholds given to computeIncisionPath, 1 for no snapping
    /// cutPointA and cutPointB are in rest position, moved with triAID and triBID at the cut time
    Data <bool> d_cutPointsInRestPosition;
    /// If positive, perform the cut once at the end of the time step reaching this time
    Data <SReal> d_cutTime;

    Data <SReal> d_snapThreshold;
    Data <SReal> d_snapThresholdBorder;

protected:
    sofa::component::statecontainer::MechanicalObject<DataTypes>* m_state = nullptr;

    TriangleSetTopologyContainer::SPtr m_topoContainer = nullptr;
    /// Pointer to the topology Modifier
    TriangleSetTopologyModifier::SPtr m_topoModifier = nullptr;
    /// Pointer to the topology geometry algorithm
    TriangleSetGeometryAlgorithms<DataTypes>* m_geometryAlgorithms = nullptr;

    type::vector< TriangleSubdivider*> m_subviders;
    type::vector< std::shared_ptr<PointToAdd> > m_pointsToAdd;
    /// Positions of the points of the last cut path, for drawing
    std::vector<Vec3> m_pathPoints;
    /// The cut at cutTime has been performed
    bool m_isCutTimeDone = false;
};


#if  !defined(SOFA_COMPONENT_TRIANGLECUTTINGCONTROLLER_CPP)
extern template class TEARING_API TriangleCuttingController<sofa::defaulttype::Vec3Types>;
#endif

} //namespace sofa::component
