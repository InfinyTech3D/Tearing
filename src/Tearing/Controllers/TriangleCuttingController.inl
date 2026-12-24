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
#define SOFA_COMPONENT_TRIANGLECUTTINGCONTROLLER_CPP
#include <Tearing/Controllers/TriangleCuttingController.h>
#include <sofa/core/visual/VisualParams.h>

#include <sofa/simulation/Node.h>

#include <sofa/core/objectmodel/KeypressedEvent.h>
#include <sofa/core/objectmodel/KeyreleasedEvent.h>
#include <sofa/simulation/AnimateEndEvent.h>

namespace sofa::component
{

using sofa::core::topology::Topology;

template <class DataTypes>
TriangleCuttingController<DataTypes>::TriangleCuttingController()
    : d_methodToTest(initData(&d_methodToTest, -1, "methodToTest", "refinement method to test"))
    , d_triangleIds(initData(&d_triangleIds, "triangleIds", "Triangles Ids to subdivide"))
    , d_triAID(initData(&d_triAID, (unsigned int)(0), "triAID", "id triangle1"))
    , d_triBID(initData(&d_triBID, (unsigned int)(0), "triBID", "id triangle2"))
    , d_performCut(initData(&d_performCut, false, "performCut", "to activate cut at the current timestep"))
    , d_cutPointA(initData(&d_cutPointA, Vec3(0.0, 0.0, 0.0), "cutPointA", "(default=[0, 0, 0])"))
    , d_cutPointB(initData(&d_cutPointB, Vec3(0.0, 0.0, 0.0), "cutPointB", "(default=[0, 0, 0])"))
    , d_cutDirection(initData(&d_cutDirection, Vec3(0.0, -1.0, 0.0), "cutDir", "(default=[0, -1, 0])"))
    , d_drawDebugCut(initData(&d_drawDebugCut, false, "drawDebugCut", "draw Debug Cut infos"))
    , d_drawPathPointRadius(initData(&d_drawPathPointRadius, SReal(0.1), "drawPathPointRadius", "radius of the spheres drawn at the cut path points"))
    , d_cutPointsInRestPosition(initData(&d_cutPointsInRestPosition, false, "cutPointsInRestPosition", "cutPointA and cutPointB are given in rest position and moved with triangles triAID and triBID at the cut time"))
    , d_cutTime(initData(&d_cutTime, SReal(-1.0), "cutTime", "if positive, perform the cut once at the end of the time step reaching this simulation time"))
    , d_snapThreshold(initData(&d_snapThreshold, SReal(1.0), "snapThreshold", "edge coefficient above which a path point snaps on a vertex, 1 for no snapping"))
    , d_snapThresholdBorder(initData(&d_snapThresholdBorder, SReal(1.0), "snapThresholdBorder", "same for the cut end points, 1 for no snapping"))
{
    this->f_listening.setValue(true);
}


template <class DataTypes>
TriangleCuttingController<DataTypes>::~TriangleCuttingController()
{
}

template <class DataTypes>
void TriangleCuttingController<DataTypes>::init()
{
    //Search for collision model corresponding to the tool.
    m_topoContainer = this->getContext()->template get<TriangleSetTopologyContainer>();
    if (m_topoContainer == nullptr)
    {
        msg_error() << "No topology found";
    }

    m_state = this->getContext()->template get< sofa::component::statecontainer::MechanicalObject<DataTypes> >();
    m_topoModifier = this->getContext()->template get<TriangleSetTopologyModifier>();
    m_geometryAlgorithms = this->getContext()->template get<TriangleSetGeometryAlgorithms<DataTypes> >();


}


template <class DataTypes>
void TriangleCuttingController<DataTypes>::clearBuffers()
{
    for (unsigned int i = 0; i < m_subviders.size(); ++i)
    {
        delete m_subviders[i];
    }
    m_subviders.clear();

    m_pointsToAdd.clear();
}


template <class DataTypes>
void TriangleCuttingController<DataTypes>::doTest()
{
    // Get points coordinates
    sofa::helper::ReadAccessor<VecCoord> x = m_state->read(sofa::core::vec_id::read_access::position)->getValue();
    sofa::Size nbrPoints = Topology::PointID(this->m_topoContainer->getNbPoints());
    
    // Get triangle to subdivide information
    const SeqTriangles& triangles = m_topoContainer->getTriangles();

    auto _triangleIds = d_triangleIds.getValue();
    if (!_triangleIds.empty())
    {
        if (_triangleIds[0] == InvalidID) // hack to remesh all
        {
            _triangleIds.clear();
            for (unsigned int triId = 0; triId < triangles.size(); ++triId)
                _triangleIds.push_back(triId);
        }
        
        computeNeighboorhoodTable(_triangleIds);

        for (TriangleSubdivider* subD : m_subviders)
        {
            const Topology::Triangle& theTri = m_topoContainer->getTriangle(subD->getTriangleIdToSplit());
            sofa::type::fixed_array<sofa::type::Vec3, 3> points = { x[theTri[0]], x[theTri[1]], x[theTri[2]] };

            subD->subdivide(points);
        }

        processSubdividers();

        return;
    }


    int method = d_methodToTest.getValue();

    for (unsigned int triId = 0; triId < triangles.size(); ++triId)
    {
        const Topology::Triangle& theTri = m_topoContainer->getTriangle(triId);
        const sofa::type::fixed_array<EdgeID, 3> edgesInTri = m_topoContainer->getEdgesInTriangle(triId);
        
        sofa::type::fixed_array<sofa::type::Vec3, 3> points = { x[theTri[0]], x[theTri[1]], x[theTri[2]] };

        if (method == 0)
        {
            msg_info() << "Process test: 1Node";
            test_subdivider_1Node(triId, theTri, nbrPoints);
        }
        else if (method == 1)
        {
            msg_info() << "Process test: 1Edge";
            test_subdivider_1Edge(triId, theTri, edgesInTri, nbrPoints);
        }
        else if (method == 2)
        {
            msg_info() << "Process test: 2Edge";
            test_subdivider_2Edge(triId, theTri, nbrPoints);
        }
        else if (method == 3)
        {
            msg_info() << "Process test: 3Edge";
            test_subdivider_3Edge(triId, theTri, nbrPoints);
        }
        else if (method == 4)
        {
            msg_info() << "Process test: 2Node";
            test_subdivider_2Node(triId, theTri, nbrPoints);
        }
        else
        {
            return;
        }

        m_subviders.back()->subdivide(points);
    }

    processSubdividers();
}



template <class DataTypes>
void TriangleCuttingController<DataTypes>::test_subdivider_1Node(const TriangleID triId, const Triangle& theTri, sofa::Size& nbrPoints)
{
    // create new points to add
    type::vector<SReal> _coefs;
    type::vector<Topology::PointID> _ancestors;
    
    for (unsigned int i = 0; i < 3; ++i)
    {
        _ancestors.push_back(theTri[i]);
        _coefs.push_back(0.3333);
    }

    std::shared_ptr<PointToAdd> PTA = std::make_shared<PointToAdd>(nbrPoints, _ancestors, _coefs);
    m_pointsToAdd.push_back(PTA);

    TriangleSubdivider* subdivider = new TriangleSubdivider(triId, theTri);
    subdivider->addPoint(PTA);

    m_subviders.push_back(subdivider);
    nbrPoints++;
}


template <class DataTypes>
void TriangleCuttingController<DataTypes>::test_subdivider_1Edge(const TriangleID triId, const Triangle& theTri, const sofa::type::fixed_array<EdgeID, 3>& edgesInTri, sofa::Size& nbrPoints)
{
    const EdgeID edgeId = 1;
    const PointID pAId = (edgeId + 1) % 3;
    const PointID pBId = (edgeId + 2) % 3;

    // create new points to add
    type::vector<SReal> _coefs;
    type::vector<Topology::PointID> _ancestors;
    _ancestors.push_back(theTri[pAId]); _coefs.push_back(0.5);
    _ancestors.push_back(theTri[pBId]); _coefs.push_back(0.5);

    std::shared_ptr<PointToAdd> PTA = std::make_shared<PointToAdd>(nbrPoints, _ancestors, _coefs);
    m_pointsToAdd.push_back(PTA);

    TriangleSubdivider* subdivider = new TriangleSubdivider(triId, theTri);
    subdivider->addPoint(PTA);
    m_subviders.push_back(subdivider);
    nbrPoints++;
}


template <class DataTypes>
void TriangleCuttingController<DataTypes>::test_subdivider_2Edge(const TriangleID triId, const Triangle& theTri, sofa::Size& nbrPoints)
{
    type::fixed_array< EdgeID, 2> edgeIds = { 0, 1 };
    TriangleSubdivider* subdivider = new TriangleSubdivider(triId, theTri);
    for (unsigned int i = 0; i < 2; i++)
    {
        const Topology::Edge localEdge = Topology::Edge((edgeIds[i] + 1) % 3, (edgeIds[i] + 2) % 3);
        const Topology::Edge theEdge = Topology::Edge(theTri[localEdge[0]], theTri[localEdge[1]]);

        type::vector<SReal> _coefs;
        type::vector<Topology::PointID> _ancestors;
        _ancestors.push_back(theEdge[0]); _coefs.push_back(0.5);
        _ancestors.push_back(theEdge[1]); _coefs.push_back(0.5);

        std::shared_ptr<PointToAdd> PTA = std::make_shared<PointToAdd>(nbrPoints, _ancestors, _coefs);
        m_pointsToAdd.push_back(PTA);
        subdivider->addPoint(PTA);
        nbrPoints++;
    }

    m_subviders.push_back(subdivider);
}


template <class DataTypes>
void TriangleCuttingController<DataTypes>::test_subdivider_3Edge(const TriangleID triId, const Triangle& theTri, sofa::Size& nbrPoints)
{
    TriangleSubdivider* subdivider = new TriangleSubdivider(triId, theTri);
    for (unsigned int i = 0; i < 3; i++)
    {
        type::vector<SReal> _coefs;
        type::vector<Topology::PointID> _ancestors;

        _ancestors.push_back(theTri[i]);
        _coefs.push_back(0.5);
        _ancestors.push_back(theTri[(i + 1) % 3]);
        _coefs.push_back(0.5);

        std::shared_ptr<PointToAdd> PTA = std::make_shared<PointToAdd>(nbrPoints, _ancestors, _coefs);
        m_pointsToAdd.push_back(PTA);
        subdivider->addPoint(PTA);
        nbrPoints++;
    }

    m_subviders.push_back(subdivider);
}


template <class DataTypes>
void TriangleCuttingController<DataTypes>::test_subdivider_2Node(const TriangleID triId, const Triangle& theTri, sofa::Size& nbrPoints)
{
    TriangleSubdivider* subdivider = new TriangleSubdivider(triId, theTri);

    // create new points to add
    // Point inside triangle
    type::vector<SReal> _coefs1;
    type::vector<Topology::PointID> _ancestors1;
    for (unsigned int i = 0; i < 3; ++i)
    {
        _ancestors1.push_back(theTri[i]);
        _coefs1.push_back(0.3333);
    }

    std::shared_ptr<PointToAdd> PTA = std::make_shared<PointToAdd>(nbrPoints, _ancestors1, _coefs1);
    m_pointsToAdd.push_back(PTA);
    subdivider->addPoint(PTA);
    nbrPoints++;

    // Point on the edge
    const EdgeID edgeId = 0;
    const PointID pAId = (edgeId + 1) % 3;
    const PointID pBId = (edgeId + 2) % 3;
    type::vector<SReal> _coefs2;
    type::vector<Topology::PointID> _ancestors2;
    _ancestors2.push_back(theTri[pAId]); _coefs2.push_back(0.5);
    _ancestors2.push_back(theTri[pBId]); _coefs2.push_back(0.5);

    std::shared_ptr<PointToAdd> PTA1 = std::make_shared<PointToAdd>(nbrPoints, _ancestors2, _coefs2);
    m_pointsToAdd.push_back(PTA1);
    subdivider->addPoint(PTA1);
    nbrPoints++;
    m_subviders.push_back(subdivider);
}


template <class DataTypes>
void TriangleCuttingController<DataTypes>::computeNeighboorhoodTable(const sofa::type::vector<TriangleID>& firstLayer)
{
    const SeqTriangles& triangles = m_topoContainer->getTriangles();
    const auto& edges = m_topoContainer->getEdges();
    const auto& triAEdges = m_topoContainer->getTrianglesAroundEdgeArray();
    const auto& edgeInTris = m_topoContainer->getEdgesInTriangleArray();

    // Get all edges to check from 1st layer without redundency
    std::set<Topology::EdgeID> edgeIDToCheck;
    for (const TriangleID triId : firstLayer)
    {
        const auto& edgesT = edgeInTris[triId];
        for (const auto edgeID : edgesT)
            edgeIDToCheck.insert(edgeID);
    }

    // create the points from the selected edges
    sofa::Size nbrPoints = m_topoContainer->getNbPoints();
    m_pointsToAdd.reserve(edgeIDToCheck.size());
    type::vector<SReal> _coefs;
    _coefs.resize(2, 0.5);
    type::vector<Topology::PointID> _ancestors;
    _ancestors.resize(2);
    for (auto edgeId : edgeIDToCheck)
    {
        // create the points
        const Topology::Edge& edge = edges[edgeId];
        _ancestors[0] = edge[0];
        _ancestors[1] = edge[1];
        std::shared_ptr<PointToAdd> PTA = std::make_shared<PointToAdd>(nbrPoints, _ancestors, _coefs);
        m_pointsToAdd.push_back(PTA);
        nbrPoints++;

        // look for the triangles
        const auto& triAE = triAEdges[edgeId];
        for (auto triID : triAE) // for each triangle around edge
        {
            bool found = false;
            TriangleSubdivider* subdivider = nullptr;

            // check if triangle already added in a subdivider
            for (unsigned int i = 0; i < m_subviders.size(); i++)
            {
                if (m_subviders[i]->getTriangleIdToSplit() == triID)
                {
                    found = true;
                    subdivider = m_subviders[i];
                    break;
                }
            }

            if (!found)
            {
                subdivider = new TriangleSubdivider(triID, triangles[triID]);
                m_subviders.push_back(subdivider);
            }

            subdivider->addPoint(PTA);
        }
    }
}


template <class DataTypes>
void TriangleCuttingController<DataTypes>::processSubdividers()
{
    // 1. Add all new points and duplicate point from snapped points
    type::vector < type::vector<SReal> > _baryCoefs;
    type::vector < type::vector< Topology::PointID > >_ancestors;

    for (auto ptA : m_pointsToAdd)
    {
        _ancestors.push_back(ptA->getAncestors());
        _baryCoefs.push_back(ptA->getCoefs());

        if (ptA->getIdClone() != sofa::InvalidID)
        {
            _ancestors.push_back(ptA->getAncestors());
            _baryCoefs.push_back(ptA->getCoefs());
        }
    }

    size_t nbrP = _ancestors.size();

    // 2. resize the point buffer in the topology
    // warn for the creation of all the points registered to be created
    m_topoModifier->addPoints(nbrP, _ancestors, _baryCoefs);

    // 3. Add all new Triangles from splitted one and remove old. With the corresponding ancestors and coefs
    type::vector<Topology::Triangle> trianglesToAdd;
    type::vector<Topology::TriangleID> trianglesToRemove;
    _ancestors.clear();
    _baryCoefs.clear();
    for (auto triSub : m_subviders)
    {
        const type::vector<TriangleToAdd*>& TTAS = triSub->getTrianglesToAdd();
        for (auto TTA : TTAS)
        {
            trianglesToAdd.push_back(TTA->m_triangle);
            _ancestors.push_back(TTA->m_ancestors);
            _baryCoefs.push_back(TTA->m_coefs);
        }
        trianglesToRemove.push_back(triSub->getTriangleIdToSplit());
    }
    std::cout << "Nbr trianglesToAdd: " << trianglesToAdd.size() << std::endl;
    m_topoModifier->addTriangles(trianglesToAdd, _ancestors, _baryCoefs);
    std::cout << "Nbr trianglesToRemove: " << trianglesToRemove.size() << std::endl;
    // 4. Propagate change to the topology and remove all Triangles registered for removal to the container
    m_topoModifier->removeTriangles(trianglesToRemove, true, true);

    // 5. clear all buffers for new cut
    clearBuffers();
}


template <class DataTypes>
Vec3 TriangleCuttingController<DataTypes>::restToCurrentPosition(TriangleID triId, const Vec3& restPoint) const
{
    const Triangle& tri = m_topoContainer->getTriangle(triId);
    sofa::helper::ReadAccessor<VecCoord> x0 = m_state->read(sofa::core::vec_id::read_access::restPosition)->getValue();
    sofa::helper::ReadAccessor<VecCoord> x = m_state->read(sofa::core::vec_id::read_access::position)->getValue();

    // barycentric coordinates of restPoint projected in the rest triangle
    const Vec3 a = type::toVec3(x0[tri[0]]), b = type::toVec3(x0[tri[1]]), c = type::toVec3(x0[tri[2]]);
    const Vec3 ab = b - a, ac = c - a, ap = restPoint - a;
    const SReal d00 = ab * ab, d01 = ab * ac, d11 = ac * ac, d20 = ap * ab, d21 = ap * ac;
    const SReal denom = d00 * d11 - d01 * d01;
    const SReal v = (d11 * d20 - d01 * d21) / denom;
    const SReal w = (d00 * d21 - d01 * d20) / denom;

    return type::toVec3(x[tri[0]]) * (1 - v - w) + type::toVec3(x[tri[1]]) * v + type::toVec3(x[tri[2]]) * w;
}

template <class DataTypes>
void TriangleCuttingController<DataTypes>::processCut()
{
    if (m_topoContainer == nullptr || m_geometryAlgorithms == nullptr || m_state == nullptr)
        return;

    const TriangleID triA = d_triAID.getValue();
    const TriangleID triB = d_triBID.getValue();
    const auto nbrTris = m_topoContainer->getNbTriangles();
    if (triA >= nbrTris || triB >= nbrTris)
    {
        msg_error() << "processCut: triAID " << triA << " or triBID " << triB << " is out of the " << nbrTris << " triangles.";
        return;
    }

    // cut points default to the centers of triA and triB
    Vec3 ptA = d_cutPointA.getValue();
    Vec3 ptB = d_cutPointB.getValue();
    if (ptA != ptB && d_cutPointsInRestPosition.getValue())
    {
        ptA = restToCurrentPosition(triA, ptA);
        ptB = restToCurrentPosition(triB, ptB);
    }
    else if (ptA == ptB)
    {
        ptA = type::toVec3(m_geometryAlgorithms->computeTriangleCenter(triA));
        ptB = type::toVec3(m_geometryAlgorithms->computeTriangleCenter(triB));
        d_cutPointA.setValue(ptA);
        d_cutPointB.setValue(ptB);
    }

    const auto pointsToAdd = m_geometryAlgorithms->computeIncisionPath(ptA, ptB, triA, triB, d_snapThreshold.getValue(), d_snapThresholdBorder.getValue());
    if (pointsToAdd.empty())
    {
        msg_error() << "processCut: no incision path from " << ptA << " in triangle " << triA << " to " << ptB << " in triangle " << triB;
        return;
    }

    // keep the path points for drawing
    m_pointsToAdd = pointsToAdd;
    m_pathPoints.clear();
    sofa::helper::ReadAccessor<VecCoord> x = m_state->read(sofa::core::vec_id::read_access::position)->getValue();
    for (const auto& pta : pointsToAdd)
    {
        Vec3 pos(0.0, 0.0, 0.0);
        for (unsigned int i = 0; i < pta->getAncestors().size(); ++i)
            pos += type::toVec3(x[pta->getAncestors()[i]]) * pta->getCoefs()[i];
        m_pathPoints.push_back(pos);
    }

    m_geometryAlgorithms->InciseAlongPath(ptA, ptB, triA, triB, pointsToAdd);
    m_topoModifier->notifyEndingEvent();
    msg_info() << "processCut: " << pointsToAdd.size() << " points on the path, " << m_topoContainer->getNbPoints() << " points and " << m_topoContainer->getNbTriangles() << " triangles after the cut.";
}


template <class DataTypes>
void TriangleCuttingController<DataTypes>::handleEvent(sofa::core::objectmodel::Event* event)
{
    if (sofa::core::objectmodel::KeypressedEvent* ev = dynamic_cast<sofa::core::objectmodel::KeypressedEvent*>(event))
    {
        dmsg_info() << "GET KEY " << ev->getKey();
        if (ev->getKey() == 'D')
        {
            doTest();
        }
        else if (ev->getKey() == 'C')
        {
            processCut();
        }
    }
    else if (dynamic_cast<sofa::simulation::AnimateEndEvent*>(event) && d_performCut.getValue())
    {
        d_performCut.setValue(false);
        processCut();
    }
    else if (auto* ev = dynamic_cast<sofa::simulation::AnimateEndEvent*>(event); ev && d_cutTime.getValue() >= 0 && !m_isCutTimeDone
        && this->getContext()->getTime() >= d_cutTime.getValue() - ev->getDt() * 0.5)
    {
        m_isCutTimeDone = true;
        processCut();
    }

}

template <class DataTypes>
void TriangleCuttingController<DataTypes>::draw(const core::visual::VisualParams* vparams)
{
    if (m_topoContainer == nullptr)
        return;

    if (!d_drawDebugCut.getValue())
        return;

    sofa::type::RGBAColor colorL = sofa::type::RGBAColor::red();
    vparams->drawTool()->drawLine(d_cutPointA.getValue(), d_cutPointB.getValue(), colorL);
    vparams->drawTool()->drawSpheres(m_pathPoints, d_drawPathPointRadius.getValue(), sofa::type::RGBAColor::red());

    std::vector<Vec3> spheresUp, spheresDown;// , float radius, const type::RGBAColor& color
    std::vector<Vec3> pointsUp, pointsDown;
    int cpt = 0;
    for (auto triSub : m_subviders)
    {
        if (cpt == 20000)
            break;
       
        const type::vector<TriangleToAdd*>& TTAS = triSub->getTrianglesToAdd();
        const type::vector<std::shared_ptr<PointToAdd>>& PTAS = triSub->getPointsToAdd();
        for (unsigned int i = 0; i < TTAS.size(); ++i)
        {
            TriangleToAdd* TTA = TTAS[i];
            sofa::type::fixed_array<sofa::type::Vec3, 3> triCoords = TTA->m_triCoords;
            sofa::type::Vec3 vecG = (triCoords[0] + triCoords[1] + triCoords[2]) / 3;;
            if (TTA->isUp)
            {
                pointsUp.push_back(triCoords[0]);
                pointsUp.push_back(triCoords[1]);
                pointsUp.push_back(triCoords[2]);
                spheresUp.push_back(vecG);
            }
            else
            {
                pointsDown.push_back(triCoords[0]);
                pointsDown.push_back(triCoords[1]);
                pointsDown.push_back(triCoords[2]);
                spheresDown.push_back(vecG);
            }
        }

        cpt++;
    }

    vparams->drawTool()->drawTriangles(pointsUp, sofa::type::RGBAColor::red());
    vparams->drawTool()->drawTriangles(pointsDown, sofa::type::RGBAColor::green());
    vparams->drawTool()->drawSpheres(spheresUp, 0.01, sofa::type::RGBAColor::red());
    vparams->drawTool()->drawSpheres(spheresDown, 0.01, sofa::type::RGBAColor::green());

}

} //namespace sofa::component
