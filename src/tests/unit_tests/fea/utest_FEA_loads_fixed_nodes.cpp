// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
//
// Loads acting on fixed FEA nodes. A fixed node has no coordinates in the system state, so the load must write
// nothing for it and apply its force to the free end only. The generalized load Q of a load contains the rows of all
// sub-blocks of its loadables (fixed ones included), so the rows of a free sub-block must be taken at their place in
// Q, whatever sub-blocks precede it.
//
// - Spring (ChLoadNodeXYZNodeXYZSpring) between a fixed ChNodeFEAxyz and a free one at distance L, rest length L0:
//   force on the free node -K*(L - L0) towards the fixed one.
// - Bushings (ChLoadNodeXYZRotNodeXYZRotBushingSpherical, ChLoadNodeXYZRotBodyBushingSpherical) between a fixed
//   ChNodeFEAxyzrot and a free node or body displaced by d along z: force -k*d along z on the free end, no torque.
// - Custom loads (ChLoadCustom, and ChLoad with a ChLoader) on a beam element whose first node is fixed: the free node
//   receives the rows of Q of the second node.
// - Stiff loads (ChLoad with a ChLoader, ChLoadCustom, ChLoadCustomMultiple) whose Jacobian is computed by finite
//   differences: after the Jacobian, the residual must contain the load at the actual state, not at the last
//   perturbed one. With a viscous load Q = -c*v the error would be c*Delta in the last velocity row.
//
// =============================================================================

#include <memory>

#include "chrono/fea/ChElementBeamEuler.h"
#include "chrono/fea/ChLoadsNodeXYZRot.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono/fea/ChNodeFEAxyzrot.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLoad.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsNodeXYZ.h"
#include "chrono/physics/ChSystemNSC.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;

// Residual vector of the loads in a container (generalized forces on the system coordinates)
static ChVectorDynamic<> LoadResidual(ChSystem& sys, std::shared_ptr<ChLoadContainer> loads) {
    sys.Setup();
    sys.Update();
    ChVectorDynamic<> R(sys.GetNumCoordsVelLevel());
    R.setZero();
    loads->IntLoadResidual_F(0, R, 1.0);
    return R;
}

TEST(FEA, load_on_fixed_node_xyz) {
    double K = 100;
    double L = 1;
    double L0 = 0.5;

    ChSystemNSC sys;
    auto mesh = chrono_types::make_shared<ChMesh>();
    sys.Add(mesh);
    auto fixed = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(0, 0, 0));
    fixed->SetFixed(true);
    mesh->AddNode(fixed);
    auto node = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(L, 0, 0));
    mesh->AddNode(node);

    auto loads = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(loads);
    loads->Add(chrono_types::make_shared<ChLoadNodeXYZNodeXYZSpring>(fixed, node, K, 0, L0));

    auto R = LoadResidual(sys, loads);
    ASSERT_EQ(R.size(), 3);
    unsigned int off = node->NodeGetOffsetVelLevel();
    EXPECT_NEAR(R(off + 0), -K * (L - L0), 1e-12);
    EXPECT_NEAR(R(off + 1), 0, 1e-12);
    EXPECT_NEAR(R(off + 2), 0, 1e-12);
}

TEST(FEA, load_on_fixed_node_xyzrot) {
    double k = 1000;
    double d = 0.01;

    for (bool to_body : {false, true}) {
        ChSystemNSC sys;
        auto mesh = chrono_types::make_shared<ChMesh>();
        sys.Add(mesh);
        auto fixed = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>());
        fixed->SetFixed(true);
        mesh->AddNode(fixed);

        auto loads = chrono_types::make_shared<ChLoadContainer>();
        sys.Add(loads);

        // free end, displaced by d along z after the bushing is created in the unloaded configuration
        std::shared_ptr<ChBodyFrame> free_end;
        unsigned int off = 0;
        if (to_body) {
            auto body = chrono_types::make_shared<ChBody>();
            sys.AddBody(body);
            loads->Add(chrono_types::make_shared<ChLoadNodeXYZRotBodyBushingSpherical>(fixed, body, ChFrame<>(), ChVector3d(k), ChVector3d(0)));
            body->SetPos(ChVector3d(0, 0, d));
            auto R = LoadResidual(sys, loads);
            ASSERT_EQ(R.size(), 6);
            off = body->GetOffset_w();
            for (int i = 0; i < 6; i++)
                EXPECT_NEAR(R(off + i), i == 2 ? -k * d : 0, 1e-9) << "node - body, row " << i;
        } else {
            auto node = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>());
            mesh->AddNode(node);
            loads->Add(chrono_types::make_shared<ChLoadNodeXYZRotNodeXYZRotBushingSpherical>(fixed, node, ChFrame<>(), ChVector3d(k), ChVector3d(0)));
            node->SetPos(ChVector3d(0, 0, d));
            auto R = LoadResidual(sys, loads);
            ASSERT_EQ(R.size(), 6);
            off = node->NodeGetOffsetVelLevel();
            for (int i = 0; i < 6; i++)
                EXPECT_NEAR(R(off + i), i == 2 ? -k * d : 0, 1e-9) << "node - node, row " << i;
        }
    }
}

// Custom load with prescribed generalized forces Q = (1, 2, ..., 12) on the two nodes of a beam element
class PrescribedLoad : public ChLoadCustom {
  public:
    PrescribedLoad(std::shared_ptr<ChLoadable> loadable) : ChLoadCustom(loadable) {}
    virtual PrescribedLoad* Clone() const override { return new PrescribedLoad(*this); }
    virtual void ComputeQ(ChState* state_x, ChStateDelta* state_w) override {
        for (int i = 0; i < load_Q.size(); i++)
            load_Q(i) = i + 1.0;
    }
    virtual bool IsStiff() override { return false; }
};

class PrescribedLoader : public ChLoader {
  public:
    PrescribedLoader(std::shared_ptr<ChLoadable> loadable) : m_loadable(loadable) { Q.setZero(loadable->GetLoadableNumCoordsVelLevel()); }
    virtual void ComputeQ(ChVectorDynamic<>* state_x, ChVectorDynamic<>* state_w) override {
        for (int i = 0; i < Q.size(); i++)
            Q(i) = i + 1.0;
    }
    virtual std::shared_ptr<ChLoadable> GetLoadable() override { return m_loadable; }

  private:
    std::shared_ptr<ChLoadable> m_loadable;
};

TEST(FEA, load_on_element_with_fixed_node) {
    for (bool with_loader : {false, true}) {
        ChSystemNSC sys;
        auto mesh = chrono_types::make_shared<ChMesh>();
        sys.Add(mesh);

        auto section = chrono_types::make_shared<ChBeamSectionEulerAdvanced>();
        section->SetAsRectangularSection(0.01, 0.01);
        section->SetYoungModulus(2e11);
        section->SetShearModulus(8e10);
        section->SetDensity(7800);
        auto nodeA = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(0, 0, 0)));
        auto nodeB = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(1, 0, 0)));
        nodeA->SetFixed(true);
        mesh->AddNode(nodeA);
        mesh->AddNode(nodeB);
        auto element = chrono_types::make_shared<ChElementBeamEuler>();
        element->SetNodes(nodeA, nodeB);
        element->SetSection(section);
        mesh->AddElement(element);

        auto loads = chrono_types::make_shared<ChLoadContainer>();
        sys.Add(loads);
        if (with_loader)
            loads->Add(chrono_types::make_shared<ChLoad>(chrono_types::make_shared<PrescribedLoader>(element)));
        else
            loads->Add(chrono_types::make_shared<PrescribedLoad>(element));

        auto R = LoadResidual(sys, loads);
        ASSERT_EQ(R.size(), 6);
        unsigned int off = nodeB->NodeGetOffsetVelLevel();
        for (int i = 0; i < 6; i++)
            EXPECT_NEAR(R(off + i), 7.0 + i, 1e-12) << (with_loader ? "ChLoad" : "ChLoadCustom") << ", row " << i;
    }
}

// Stiff viscous loads Q = -c*v on ChNodeFEAxyz nodes, with Jacobians by finite differences
const double c_visc = 1e4;

class ViscousLoader : public ChLoader {
  public:
    ViscousLoader(std::shared_ptr<ChNodeFEAxyz> node) : m_node(node) { Q.setZero(3); }
    virtual void ComputeQ(ChVectorDynamic<>* state_x, ChVectorDynamic<>* state_w) override { Q = -c_visc * (state_w ? *state_w : m_node->GetPosDt().eigen()); }
    virtual std::shared_ptr<ChLoadable> GetLoadable() override { return m_node; }
    virtual bool IsStiff() override { return true; }

  private:
    std::shared_ptr<ChNodeFEAxyz> m_node;
};

class ViscousLoad : public ChLoadCustom {
  public:
    ViscousLoad(std::shared_ptr<ChNodeFEAxyz> node) : ChLoadCustom(node) {}
    virtual ViscousLoad* Clone() const override { return new ViscousLoad(*this); }
    virtual void ComputeQ(ChState* state_x, ChStateDelta* state_w) override { load_Q = -c_visc * (*state_w); }
    virtual bool IsStiff() override { return true; }
};

class ViscousLoadMultiple : public ChLoadCustomMultiple {
  public:
    ViscousLoadMultiple(std::shared_ptr<ChNodeFEAxyz> nodeA, std::shared_ptr<ChNodeFEAxyz> nodeB) : ChLoadCustomMultiple(nodeA, nodeB) {}
    virtual ViscousLoadMultiple* Clone() const override { return new ViscousLoadMultiple(*this); }
    virtual void ComputeQ(ChState* state_x, ChStateDelta* state_w) override { load_Q = -c_visc * (*state_w); }
    virtual bool IsStiff() override { return true; }
};

TEST(FEA, stiff_load_residual_after_jacobian) {
    for (int type = 0; type < 3; type++) {
        ChSystemNSC sys;
        auto mesh = chrono_types::make_shared<ChMesh>();
        sys.Add(mesh);
        auto nodeA = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(0, 0, 0));
        auto nodeB = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(1, 0, 0));
        mesh->AddNode(nodeA);
        mesh->AddNode(nodeB);
        nodeA->SetPosDt(ChVector3d(0.1, -0.2, 0.3));
        nodeB->SetPosDt(ChVector3d(-0.4, 0.5, 0.6));

        auto loads = chrono_types::make_shared<ChLoadContainer>();
        sys.Add(loads);
        if (type == 0) {
            loads->Add(chrono_types::make_shared<ChLoad>(chrono_types::make_shared<ViscousLoader>(nodeA)));
            loads->Add(chrono_types::make_shared<ChLoad>(chrono_types::make_shared<ViscousLoader>(nodeB)));
        } else if (type == 1) {
            loads->Add(chrono_types::make_shared<ViscousLoad>(nodeA));
            loads->Add(chrono_types::make_shared<ViscousLoad>(nodeB));
        } else {
            loads->Add(chrono_types::make_shared<ViscousLoadMultiple>(nodeA, nodeB));
        }

        auto R = LoadResidual(sys, loads);  // the update computes the load, then its Jacobian
        ASSERT_EQ(R.size(), 6);
        for (auto& node : {nodeA, nodeB}) {
            unsigned int off = node->NodeGetOffsetVelLevel();
            for (int i = 0; i < 3; i++)
                EXPECT_NEAR(R(off + i), -c_visc * node->GetPosDt()[i], 1e-9 * c_visc) << "load type " << type << ", row " << off + i;
        }
    }
}
