// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2014 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Alessandro Tasora
// =============================================================================
//
// Demo code about
// - archives for serialization,
// - serialization, with versioning and dynamic creation (class factory)
//
// =============================================================================

#include "gtest/gtest.h"

#include <memory>
#include <sstream>
#include <typeinfo>
#include <typeindex>

#include "chrono/serialization/ChArchive.h"
#include "chrono/serialization/ChArchiveBinary.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/serialization/ChObjectExplorer.h"
#include "chrono/serialization/ChArchiveXML.h"
#include "chrono/solver/ChSolverPSOR.h"

#include "chrono/physics/ChShaftsPlanetary.h"
#include "chrono/physics/ChShaftsClutch.h"
#include "chrono/physics/ChBodyEasy.h"

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"

#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkTSDA.h"

using namespace chrono;

enum ExplorerMode { Idle = 0, Running = 1 };

CH_ENUM_MAPPER_BEGIN(ExplorerMode_mapper, ExplorerMode)
CH_ENUM_VAL(Idle)
CH_ENUM_VAL(Running, "running_mode_with_a_long_descriptive_name")
CH_ENUM_MAPPER_END(ExplorerMode_mapper)

struct ExplorerEnumSample {
    ExplorerMode mode = Running;

    void ArchiveOut(ChArchiveOut& archive_out) {
        archive_out << CHNVP(ExplorerMode_mapper(mode), "mode");
    }
};

namespace chrono {

struct VersionedArchiveSample {
    int value = 0;
    int loaded_version = -1;

    void ArchiveOut(ChArchiveOut& archive_out) {
        archive_out.VersionWrite<VersionedArchiveSample>();
        archive_out << CHNVP(value);
    }

    void ArchiveIn(ChArchiveIn& archive_in) {
        loaded_version = archive_in.VersionRead<VersionedArchiveSample>();
        archive_in >> CHNVP(value);
    }
};

CH_CLASS_VERSION(VersionedArchiveSample, 2)

}  // namespace chrono

namespace {

struct CastBaseA {
    int a = 1;
    virtual ~CastBaseA() = default;
};

struct CastBaseB {
    int b = 2;
    virtual ~CastBaseB() = default;
};

struct CastDerived : CastBaseA, CastBaseB {};
struct CastFurther : CastDerived {};

struct CastUnrelated {
    virtual ~CastUnrelated() = default;
};

struct UnregisteredLeft {
    virtual ~UnregisteredLeft() = default;
};
struct UnregisteredRight {
    virtual ~UnregisteredRight() = default;
};
struct UnregisteredDerived : UnregisteredLeft, UnregisteredRight {};
struct UnregisteredFurther : UnregisteredDerived {};

struct DiamondTop {
    virtual ~DiamondTop() = default;
};
struct DiamondLeft : DiamondTop {};
struct DiamondRight : DiamondTop {};
struct DiamondDerived : DiamondLeft, DiamondRight {};
struct DiamondFurther : DiamondDerived {};

struct VirtualTop {
    virtual ~VirtualTop() = default;
};
struct VirtualLeft : virtual VirtualTop {};
struct VirtualRight : virtual VirtualTop {};
struct VirtualDerived : VirtualLeft, VirtualRight {};
struct VirtualFurther : VirtualDerived {};

struct NonPolyBase {
    int base = 3;
};
struct NonPolyDerived : NonPolyBase {
    int derived = 4;
};

struct CustomArchiveNameSample {};

CH_UPCASTING(CastDerived, CastBaseA)
CH_UPCASTING(CastDerived, CastBaseB)
CH_UPCASTING(DiamondLeft, DiamondTop)
CH_UPCASTING(DiamondRight, DiamondTop)
CH_UPCASTING(DiamondDerived, DiamondLeft)
CH_UPCASTING(DiamondDerived, DiamondRight)
CH_UPCASTING(VirtualLeft, VirtualTop)
CH_UPCASTING(VirtualRight, VirtualTop)
CH_UPCASTING(VirtualDerived, VirtualLeft)
CH_UPCASTING(VirtualDerived, VirtualRight)
CH_UPCASTING(NonPolyDerived, NonPolyBase)
CH_FACTORY_REGISTER_CUSTOMNAME(CustomArchiveNameSample, custom_archive_name_sample)

static_assert(std::is_same<ChNameValue<int>, ChValueSpecific<int>>::value, "ChNameValue must be an alias of ChValueSpecific");

template <typename OutArchive, typename InArchive>
void TestClusteredVersionRead() {
    std::stringstream buffer;
    {
        VersionedArchiveSample first;
        VersionedArchiveSample second;
        first.value = 17;
        second.value = 42;
        OutArchive archive_out(buffer);
        archive_out << CHNVP(first, "first") << CHNVP(second, "second");
    }

    VersionedArchiveSample first;
    VersionedArchiveSample second;
    InArchive archive_in(buffer);
    archive_in >> CHNVP(first, "first") >> CHNVP(second, "second");

    EXPECT_EQ(first.loaded_version, 2);
    EXPECT_EQ(second.loaded_version, 2);
    EXPECT_EQ(first.value, 17);
    EXPECT_EQ(second.value, 42);
}

}  // namespace

TEST(ChValueCast, SameTypeAndUnregisteredDynamicType) {
    CastDerived derived;
    ChValueSpecific<CastDerived> derived_value(derived, "derived", 0);
    ChValue& erased_derived = derived_value;
    EXPECT_EQ(erased_derived.PointerCast<CastDerived>(), &derived);
    EXPECT_EQ(erased_derived.PointerCast<CastUnrelated>(), nullptr);

    UnregisteredDerived unregistered;
    UnregisteredLeft& left = unregistered;
    UnregisteredRight& right = unregistered;
    ChValueSpecific<UnregisteredLeft> left_value(left, "left", 0);
    ChValueSpecific<UnregisteredRight> right_value(right, "right", 0);
    ChValue& erased_left = left_value;
    ChValue& erased_right = right_value;
    EXPECT_EQ(erased_left.PointerCast<UnregisteredDerived>(), &unregistered);
    EXPECT_EQ(erased_right.PointerCast<UnregisteredDerived>(), &unregistered);
    EXPECT_EQ(erased_right.PointerCast<UnregisteredRight>(), &right);

    UnregisteredFurther further;
    UnregisteredLeft& further_left = further;
    ChValueSpecific<UnregisteredLeft> further_value(further_left, "further", 0);
    ChValue& erased_further = further_value;
    EXPECT_EQ(erased_further.PointerCast<UnregisteredDerived>(), nullptr);
}

TEST(ChValueCast, MultipleInheritanceDowncastAndCrosscast) {
    CastDerived derived;
    ChValueSpecific<CastDerived> derived_value(derived, "derived", 0);
    ChValue& erased_derived = derived_value;
    EXPECT_EQ(erased_derived.PointerCast<CastBaseA>(), static_cast<CastBaseA*>(&derived));
    EXPECT_EQ(erased_derived.PointerCast<CastBaseB>(), static_cast<CastBaseB*>(&derived));
    EXPECT_EQ(erased_derived.PointerCast<const CastBaseB>(), static_cast<const CastBaseB*>(&derived));

    CastBaseA& base_a = derived;
    CastBaseB& base_b = derived;
    ChValueSpecific<CastBaseA> a_value(base_a, "a", 0);
    ChValueSpecific<CastBaseB> b_value(base_b, "b", 0);
    ChValue& erased_a = a_value;
    ChValue& erased_b = b_value;
    EXPECT_EQ(erased_a.PointerCast<CastDerived>(), &derived);
    EXPECT_EQ(erased_b.PointerCast<CastDerived>(), &derived);
    EXPECT_EQ(erased_a.PointerCast<CastBaseB>(), &base_b);
    EXPECT_EQ(erased_b.PointerCast<CastBaseA>(), &base_a);

    CastBaseA unrelated;
    ChValueSpecific<CastBaseA> unrelated_value(unrelated, "unrelated", 0);
    ChValue& erased_unrelated = unrelated_value;
    EXPECT_EQ(erased_unrelated.PointerCast<CastDerived>(), nullptr);
    EXPECT_EQ(erased_unrelated.PointerCast<CastBaseB>(), nullptr);
}

TEST(ChValueCast, NonVirtualDiamond) {
    DiamondFurther further;
    DiamondDerived& derived = further;
    DiamondLeft& left = further;
    DiamondRight& right = further;
    DiamondTop& top = left;

    ChValueSpecific<DiamondDerived> derived_value(derived, "derived", 0);
    ChValueSpecific<DiamondLeft> left_value(left, "left", 0);
    ChValueSpecific<DiamondTop> top_value(top, "top", 0);
    ChValue& erased_derived = derived_value;
    ChValue& erased_left = left_value;
    ChValue& erased_top = top_value;

    EXPECT_EQ(erased_derived.PointerCast<DiamondTop>(), nullptr);
    EXPECT_EQ(erased_left.PointerCast<DiamondTop>(), static_cast<DiamondTop*>(&left));
    EXPECT_EQ(erased_left.PointerCast<DiamondRight>(), &right);
    EXPECT_EQ(erased_top.PointerCast<DiamondDerived>(), &derived);
}

TEST(ChValueCast, VirtualDiamond) {
    VirtualFurther further;
    VirtualDerived& derived = further;
    VirtualLeft& left = further;
    VirtualRight& right = further;
    VirtualTop& top = further;

    ChValueSpecific<VirtualDerived> derived_value(derived, "derived", 0);
    ChValueSpecific<VirtualLeft> left_value(left, "left", 0);
    ChValueSpecific<VirtualTop> top_value(top, "top", 0);
    ChValue& erased_derived = derived_value;
    ChValue& erased_left = left_value;
    ChValue& erased_top = top_value;

    EXPECT_EQ(erased_derived.PointerCast<VirtualTop>(), &top);
    EXPECT_EQ(erased_left.PointerCast<VirtualRight>(), &right);
    EXPECT_EQ(erased_top.PointerCast<VirtualDerived>(), &derived);
}

TEST(ChValueCast, NonPolymorphicDowncastFails) {
    NonPolyDerived derived;
    ChValueSpecific<NonPolyDerived> derived_value(derived, "derived", 0);
    ChValue& erased_derived = derived_value;
    EXPECT_EQ(erased_derived.PointerCast<NonPolyBase>(), static_cast<NonPolyBase*>(&derived));

    NonPolyBase& base = derived;
    ChValueSpecific<NonPolyBase> base_value(base, "base", 0);
    ChValue& erased_base = base_value;
    EXPECT_EQ(erased_base.PointerCast<NonPolyDerived>(), nullptr);
}

TEST(ChValueCast, NullAndClonedValues) {
    ChValueSpecific<CastBaseA> null_value(nullptr, "null");
    ChValue& erased_null = null_value;
    EXPECT_EQ(erased_null.PointerCast<CastBaseA>(), nullptr);
    EXPECT_EQ(erased_null.PointerCast<CastDerived>(), nullptr);
    EXPECT_EQ(erased_null.PointerCast<CastBaseB>(), nullptr);

    std::unique_ptr<ChValue> clone(erased_null.new_clone());
    ASSERT_NE(clone, nullptr);
    EXPECT_TRUE(clone->IsNull());
    EXPECT_EQ(clone->PointerCast<CastDerived>(), nullptr);
}

TEST(ChValueCast, MergedNameValuePreservesValueAndMetadata) {
    int answer = 42;
    ChNameValue<int> value("answer", answer, NVP_SHALLOW, ChCausalityType::parameter, ChVariabilityType::fixed);
    EXPECT_EQ(value.name(), "answer");
    EXPECT_EQ(value.flags(), NVP_SHALLOW);
    EXPECT_EQ(value.GetCausality(), ChCausalityType::parameter);
    EXPECT_EQ(value.GetVariability(), ChVariabilityType::fixed);
    EXPECT_EQ(&value.value(), &answer);
    EXPECT_EQ(&value.const_value(), &answer);

    ChNameValue<int> copy(value);
    copy.value() = 43;
    EXPECT_EQ(answer, 43);
    EXPECT_EQ(copy.name(), "answer");
    EXPECT_EQ(copy.GetCausality(), ChCausalityType::parameter);

    ChValue& erased = copy;
    EXPECT_STREQ(erased.name(), "answer");
    EXPECT_EQ(erased.PointerCast<int>(), &answer);
    std::unique_ptr<ChValue> clone(erased.new_clone());
    ASSERT_NE(clone, nullptr);
    EXPECT_EQ(clone->PointerCast<int>(), &answer);
    EXPECT_EQ(clone->GetCausality(), ChCausalityType::parameter);
}

TEST(ChCastingMap, LegacyRawOverloadsAndFailureBehavior) {
    CastDerived derived;
    void* derived_ptr = static_cast<void*>(&derived);
    CastBaseB* base = static_cast<CastBaseB*>(&derived);
    auto base_ptr = static_cast<void*>(base);

    EXPECT_EQ(ChCastingMap::Convert("CastDerived", "CastBaseB", derived_ptr), base_ptr);
    EXPECT_EQ(ChCastingMap::Convert(std::type_index(typeid(CastDerived*)), std::type_index(typeid(CastBaseB*)), derived_ptr), base_ptr);
    EXPECT_EQ(ChCastingMap::Convert("CastDerived", std::type_index(typeid(CastBaseB*)), derived_ptr), base_ptr);
    EXPECT_EQ(ChCastingMap::Convert(std::type_index(typeid(CastDerived*)), "CastBaseB", derived_ptr), base_ptr);

    EXPECT_EQ(ChCastingMap::Convert(std::type_index(typeid(CastBaseB*)), std::type_index(typeid(CastDerived*)), base_ptr), base_ptr);
    EXPECT_EQ(ChCastingMap::Convert("unknown", "CastBaseB", derived_ptr), derived_ptr);
    EXPECT_EQ(ChCastingMap::Convert("CastDerived", "unknown", derived_ptr), derived_ptr);
    EXPECT_EQ(ChCastingMap::Convert("CastDerived", std::type_index(typeid(CastUnrelated*)), derived_ptr), derived_ptr);
}

TEST(ChCastingMap, LegacySharedOverloadsPreserveAdjustmentAndOwnership) {
    auto derived = std::make_shared<CastDerived>();
    CastBaseB* base = static_cast<CastBaseB*>(derived.get());
    std::shared_ptr<void> derived_ptr = derived;

    auto converted = ChCastingMap::Convert("CastDerived", "CastBaseB", derived_ptr);
    EXPECT_EQ(converted.get(), base);
    converted = ChCastingMap::Convert(std::type_index(typeid(CastDerived*)), std::type_index(typeid(CastBaseB*)), derived_ptr);
    EXPECT_EQ(converted.get(), base);
    converted = ChCastingMap::Convert("CastDerived", std::type_index(typeid(CastBaseB*)), derived_ptr);
    EXPECT_EQ(converted.get(), base);
    converted = ChCastingMap::Convert(std::type_index(typeid(CastDerived*)), "CastBaseB", derived_ptr);
    EXPECT_EQ(converted.get(), base);

    std::shared_ptr<void> base_ptr(derived, base);
    converted = ChCastingMap::Convert(std::type_index(typeid(CastBaseB*)), std::type_index(typeid(CastDerived*)), base_ptr);
    EXPECT_EQ(converted.get(), base);
    converted.reset();
    EXPECT_EQ(derived.use_count(), 3);  // derived_ptr and base_ptr
}

TEST(ChClassFactory, CustomNameUsesRequestedTag) {
    EXPECT_TRUE(ChClassFactory::IsClassRegistered("custom_archive_name_sample"));
    EXPECT_EQ(ChClassFactory::GetClassTagName(std::type_index(typeid(CustomArchiveNameSample))), "custom_archive_name_sample");
}

TEST(ChArchiveBinary, ClusteredVersionIsCached) {
    TestClusteredVersionRead<ChArchiveOutBinary, ChArchiveInBinary>();
}

TEST(ChArchiveJSON, ClusteredVersionIsCached) {
    TestClusteredVersionRead<ChArchiveOutJSON, ChArchiveInJSON>();
}

TEST(ChArchiveXML, ClusteredVersionIsCached) {
    TestClusteredVersionRead<ChArchiveOutXML, ChArchiveInXML>();
}

TEST(ChArchiveBinary, MissingTokenToleranceDefaultsToFalse) {
    std::stringstream buffer;
    ChArchiveInBinary archive_in(buffer);
    EXPECT_FALSE(archive_in.CanTolerateMissingTokens());
    EXPECT_FALSE(archive_in.GetTolerateMissingTokens());
}

TEST(ChArchiveJSON, MissingVersionUsesLatestSentinel) {
    std::stringstream buffer("{}");
    ChArchiveInJSON archive_in(buffer);
    ASSERT_TRUE(archive_in.TryTolerateMissingTokens(true));
    EXPECT_EQ(archive_in.VersionRead<VersionedArchiveSample>(), 99999);
    EXPECT_EQ(archive_in.VersionRead(), 99999);
}

TEST(ChArchiveXML, MissingVersionUsesLatestSentinel) {
    std::stringstream buffer("<archive/>");
    ChArchiveInXML archive_in(buffer);
    ASSERT_TRUE(archive_in.TryTolerateMissingTokens(true));
    EXPECT_EQ(archive_in.VersionRead<VersionedArchiveSample>(), 99999);
    EXPECT_EQ(archive_in.VersionRead(), 99999);
}

TEST(ChArchiveXML, AutomaticNameWithFlags) {
    std::stringstream buffer;
    {
        int value = 42;
        ChArchiveOutXML archive_out(buffer);
        archive_out << CHNVP(value, NVP_SHALLOW);
    }
    EXPECT_EQ(buffer.str(), "<value>42</value>\n");

    int value = 0;
    ChArchiveInXML archive_in(buffer);
    archive_in >> CHNVP(value, NVP_SHALLOW);
    EXPECT_EQ(value, 42);
}

const double ABS_ERR = 1e-5;
enum class ArchiveType { BINARY, JSON, XML };
const std::string out_dir = GetChronoTestOutputPath() + "/ch_archive/";

TEST(ChObjectExplorer, EnumValueLifetime) {
    ExplorerEnumSample sample;
    ChObjectExplorer explorer;

    std::string mode;
    ASSERT_TRUE(explorer.FetchValue(mode, sample, "mode"));
    EXPECT_EQ(mode, "running_mode_with_a_long_descriptive_name");

    auto& values = explorer.FetchValues(sample, "*");
    ASSERT_EQ(values.size(), 1u);
    EXPECT_TRUE(values.front()->GetTypeid() == std::type_index(typeid(std::string)));
    EXPECT_NE(dynamic_cast<ChValueSpecific<std::string>*>(values.front()), nullptr);
    EXPECT_EQ(*static_cast<std::string*>(values.front()->GetRawPtr()), "running_mode_with_a_long_descriptive_name");

    std::unique_ptr<ChValue> clone(values.front()->new_clone());
    ASSERT_NE(clone, nullptr);
    EXPECT_EQ(*static_cast<std::string*>(clone->GetRawPtr()), "running_mode_with_a_long_descriptive_name");
}

TEST(ChArchiveJSON, ChSparseMatrix) {
    if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
        std::cout << "Error creating directory " << out_dir << std::endl;
        return;
    }

    std::string outputfile = std::string(::testing::UnitTest::GetInstance()->current_test_suite()->name()) + "_" +
                             std::string(::testing::UnitTest::GetInstance()->current_test_info()->name()) +
                             std::string(".json");
    outputfile = out_dir + outputfile;

    ChSparseMatrix myMat_before;
    int rows = 3, cols = 3;

    {
        ChSparseMatrix myMat;
        myMat.resize(rows, cols);
        myMat.coeffRef(0, 0) = 1.1;
        myMat.coeffRef(0, 1) = 1.2;
        myMat.coeffRef(2, 2) = 3.3;
        myMat_before = myMat;

        std::ofstream mfileo(outputfile);
        ChArchiveOutJSON archive_out(mfileo);
        archive_out << CHNVP(myMat);
    }

    std::ifstream mfilei(outputfile);
    ChArchiveInJSON archive_in(mfilei);
    ChSparseMatrix myMat;
    archive_in >> CHNVP(myMat);

    for (auto i = 0; i < rows; ++i) {
        for (auto j = 0; j < cols; ++j) {
            ASSERT_DOUBLE_EQ(myMat_before.coeff(i, j), myMat.coeff(i, j));
        }
    }
}

TEST(ChArchiveJSON, ChComplexSparseMatrix) {
    if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
        std::cout << "Error creating directory " << out_dir << std::endl;
        return;
    }

    std::string outputfile = std::string(::testing::UnitTest::GetInstance()->current_test_suite()->name()) + "_" +
                             std::string(::testing::UnitTest::GetInstance()->current_test_info()->name()) +
                             std::string(".json");

    outputfile = out_dir + outputfile;

    ChComplexSparseMatrix myMat_before;
    int rows = 3, cols = 3;

    {
        ChComplexSparseMatrix myMat;
        myMat.resize(rows, cols);
        myMat.coeffRef(0, 0) = std::complex<double>(1.1, 3.3);
        myMat.coeffRef(1, 0) = std::complex<double>(2.1, 1.2);
        myMat.coeffRef(2, 2) = std::complex<double>(3.3, 1.1);
        myMat_before = myMat;

        std::ofstream mfileo(outputfile);
        ChArchiveOutJSON archive_out(mfileo);
        archive_out << CHNVP(myMat);
    }

    std::ifstream mfilei(outputfile);
    ChArchiveInJSON archive_in(mfilei);
    ChComplexSparseMatrix myMat;
    archive_in >> CHNVP(myMat);

    for (auto i = 0; i < rows; ++i) {
        for (auto j = 0; j < cols; ++j) {
            ASSERT_DOUBLE_EQ(myMat_before.coeff(i, j).real(), myMat.coeff(i, j).real());
            ASSERT_DOUBLE_EQ(myMat_before.coeff(i, j).imag(), myMat.coeff(i, j).imag());
        }
    }
}

void assemble_fourbar(ChSystemNSC& system) {
    system.SetGravitationalAcceleration(ChVector3d(0, -9.81, 0));

    // Joint coords
    ChFrame<> frameO(ChVector3d(0, 0, 0), QUNIT);
    ChFrame<> frameA(ChVector3d(1, 1, 0), QUNIT);
    ChFrame<> frameB(ChVector3d(3, 1, 0), QUNIT);
    ChFrame<> frameC(ChVector3d(3, 0, 0), QUNIT);

    // Bodies
    auto floor = chrono_types::make_shared<ChBody>();
    floor->SetFixed(true);
    system.Add(floor);

    auto crank = chrono_types::make_shared<ChBody>();
    crank->SetPos((frameO.GetPos() + frameA.GetPos()) / 2.);
    system.Add(crank);

    auto rod = chrono_types::make_shared<ChBody>();
    rod->SetPos((frameA.GetPos() + frameB.GetPos()) / 2.);
    system.Add(rod);

    auto rocker = chrono_types::make_shared<ChBody>();
    rocker->SetPos((frameB.GetPos() + frameC.GetPos()) / 2.);
    system.Add(rocker);

    auto linkO = chrono_types::make_shared<ChLinkMotorRotationAngle>();
    linkO->SetName("linkO");
    linkO->Initialize(crank, floor, ChFrame<>());
    linkO->SetMotorFunction(chrono_types::make_shared<ChFunctionPoly345>(3.14, 1));
    system.Add(linkO);

    auto linkA = chrono_types::make_shared<ChLinkMateRevolute>();
    linkA->Initialize(rod, crank, frameA);
    linkA->SetName("linkA");
    system.Add(linkA);

    auto linkB = chrono_types::make_shared<ChLinkMateRevolute>();
    linkB->Initialize(rocker, rod, frameB);
    linkB->SetName("linkB");
    system.Add(linkB);

    auto linkC = chrono_types::make_shared<ChLinkMateRevolute>();
    linkC->Initialize(rocker, floor, frameC);
    // linkC->Initialize(floor, rocker, frameC);
    linkC->SetName("linkC");
    system.Add(linkC);
}

void assemble_pendulum(ChSystemNSC& system) {
    system.SetGravitationalAcceleration(ChVector3d(0.0, -9.81, 0.0));

    auto floor = chrono_types::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->SetName("floor");
    floor->SetTag(100);
    system.Add(floor);

    auto moving_body = chrono_types::make_shared<ChBody>();
    moving_body->SetPos(ChVector3d(1.0, -1.0, 1.0));
    moving_body->SetName("moving_body");
    moving_body->SetTag(101);
    system.Add(moving_body);

    auto link = chrono_types::make_shared<ChLinkMateRevolute>();
    link->Initialize(moving_body, floor, ChFrame<>());
    // auto link = chrono_types::make_shared<ChLinkLockRevolute>();
    // link->Initialize(moving_body, floor, ChCoordsys<>());
    system.Add(link);
}

void assemble_gear_and_pulleys(ChSystemNSC& sys) {
    sys.SetGravitationalAcceleration(ChVector3d(0, -10, 0));
    // Create a Chrono physical system

    // Contact material shared among all bodies
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();

    // Shared visualization material
    auto vis_mat = chrono_types::make_shared<ChVisualMaterial>();
    vis_mat->SetKdTexture(GetChronoDataFile("textures/pinkwhite.png"));

    // Create all the rigid bodies.

    double radA = 2;
    double radB = 4;

    // ...the truss
    auto mbody_truss = chrono_types::make_shared<ChBodyEasyBox>(20, 10, 2, 1000, true, false, mat);
    sys.Add(mbody_truss);
    mbody_truss->SetFixed(true);
    mbody_truss->SetPos(ChVector3d(0, 0, 3));

    // ...the first gear
    auto mbody_gearA = chrono_types::make_shared<ChBodyEasyCylinder>(ChAxis::Y, radA, 0.5, 1000, true, false, mat);
    // auto mbody_gearA = chrono_types::make_shared<ChBodyEasyBox>(20, 10, 2, 1000, true, false, mat);
    sys.Add(mbody_gearA);
    mbody_gearA->SetPos(ChVector3d(0, 0, -1));
    mbody_gearA->SetRot(QuatFromAngleAxis(CH_PI / 2, VECT_X));
    mbody_gearA->GetVisualShape(0)->SetMaterial(0, vis_mat);

    // ...impose rotation speed between the first gear and the fixed truss
    auto link_motor = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
    link_motor->Initialize(mbody_gearA, mbody_truss, ChFrame<>(ChVector3d(0, 0, 0), QUNIT));
    link_motor->SetSpeedFunction(chrono_types::make_shared<ChFunctionConst>(6));
    sys.AddLink(link_motor);

    // ...the second gear
    double interaxis12 = radA + radB;
    auto mbody_gearB = chrono_types::make_shared<ChBodyEasyCylinder>(ChAxis::Y, radB, 0.4, 1000, true, false, mat);
    sys.Add(mbody_gearB);
    mbody_gearB->SetPos(ChVector3d(interaxis12, 0, -1));
    mbody_gearB->SetRot(QuatFromAngleAxis(CH_PI / 2, VECT_X));
    mbody_gearB->GetVisualShape(0)->SetMaterial(0, vis_mat);

    // ... the second gear is fixed to the rotating bar
    auto link_revolute = chrono_types::make_shared<ChLinkLockRevolute>();
    link_revolute->Initialize(mbody_gearB, mbody_truss, ChFrame<>(ChVector3d(interaxis12, 0, 0), QUNIT));  // TEMP
    // link_revolute->Initialize(mbody_gearB, mbody_train, ChCoordsys<>(ChVector3d(interaxis12, 0, 0), QUNIT));
    sys.AddLink(link_revolute);

    auto link_gearAB = chrono_types::make_shared<ChLinkLockGear>();
    link_gearAB->Initialize(mbody_gearA, mbody_gearB, ChFrame<>());
    link_gearAB->SetFrameShaft1(ChFrame<>(VNULL, chrono::QuatFromAngleX(-CH_PI_2)));
    link_gearAB->SetFrameShaft2(ChFrame<>(VNULL, chrono::QuatFromAngleX(-CH_PI_2)));
    link_gearAB->SetTransmissionRatio(radA / radB);
    link_gearAB->SetEnforcePhase(true);
    sys.AddLink(link_gearAB);
}

void assemble_spring(ChSystemNSC& system) {
    system.SetGravitationalAcceleration(ChVector3d(0.0, -9.81, 0.0));

    auto floor = chrono_types::make_shared<ChBody>();
    floor->SetFixed(true);
    system.Add(floor);

    auto moving_body = chrono_types::make_shared<ChBody>();
    moving_body->SetPos(ChVector3d(0.5, -1.0, 0.2));
    system.Add(moving_body);

    auto spring = chrono_types::make_shared<ChLinkTSDA>();
    spring->Initialize(floor, moving_body, true, ChVector3d(0, 0, 0), ChVector3d(0, 0.1, 0));
    spring->SetRestLength(0.8);
    spring->SetSpringCoefficient(50);
    spring->SetDampingCoefficient(1);
    spring->SetActuatorForce(2);
    system.AddLink(spring);
}

void assemble_pendulum_visual(ChSystemNSC& system) {
    system.SetGravitationalAcceleration(ChVector3d(0.0, -9.81, 0.0));

    auto floor = chrono_types::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->SetName("floor");
    floor->SetTag(100);
    system.Add(floor);

    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.4f);
    mat->SetCompliance(0.0);
    mat->SetComplianceT(0.0);
    mat->SetDampingF(0.2f);

    auto moving_body = chrono_types::make_shared<ChBodyEasyBox>(3.96, 2, 4,  // x,y,z size
                                                                100,         // density
                                                                true,        // visualization?
                                                                false,       // collision?
                                                                mat);        // contact material
    // auto moving_body = chrono_types::make_shared<ChBody>();
    moving_body->SetPos(ChVector3d(1.0, -1.0, 1.0));
    moving_body->SetName("moving_body");
    moving_body->SetTag(101);
    system.Add(moving_body);

    // auto link = chrono_types::make_shared<ChLinkMateRevolute>();
    // link->Initialize(moving_body, floor, ChFrame<>());
    auto link = chrono_types::make_shared<ChLinkLockRevolute>();
    link->Initialize(moving_body, floor, ChFrame<>());
    system.Add(link);
}

void create_test(std::function<void(ChSystemNSC&)> assembler_fun,
                 ArchiveType outtype,
                 std::string outputfilename = "") {
    if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
        std::cout << "Error creating directory " << out_dir << std::endl;
        return;
    }

    std::string outputfile;
    if (outputfilename.compare("") == 0)
        outputfile = std::string(::testing::UnitTest::GetInstance()->current_test_suite()->name()) + "_" +
                     std::string(::testing::UnitTest::GetInstance()->current_test_info()->name());
    else
        outputfile = outputfilename;

    outputfile = out_dir + outputfile;

    std::string extension;
    switch (outtype) {
        case ArchiveType::BINARY:
            extension = ".dat";
            break;
        case ArchiveType::JSON:
            extension = ".json";
            break;
        case ArchiveType::XML:
            extension = ".xml";
            break;
    };

    double timestep = 0.01;
    int step_num = 2000;

    std::shared_ptr<ChState> state_before_archive;
    std::shared_ptr<ChState> state_after_archive;

    {
        ChSystemNSC system;

        assembler_fun(system);

        std::ofstream outstreamfile(outputfile + extension);
        std::shared_ptr<ChArchiveOut> archiveout;

        switch (outtype) {
            case ArchiveType::BINARY:
                archiveout = chrono_types::make_shared<ChArchiveOutBinary>(outstreamfile);
                break;
            case ArchiveType::JSON:
                archiveout = chrono_types::make_shared<ChArchiveOutJSON>(outstreamfile);
                break;
            case ArchiveType::XML:
                archiveout = chrono_types::make_shared<ChArchiveOutXML>(outstreamfile);
                break;
        };

        *archiveout << CHNVP(system);

        for (int step = 0; step < step_num; ++step) {
            system.DoStepDynamics(timestep);
        }

        state_before_archive = chrono_types::make_shared<ChState>(system.GetNumCoordsPosLevel(), &system);
        auto state_delta_dummy = chrono_types::make_shared<ChStateDelta>(system.GetNumCoordsVelLevel(), &system);
        double time_dummy;
        system.StateGather(*state_before_archive, *state_delta_dummy, time_dummy);
    }

    std::ifstream instreamfile(outputfile + extension);
    std::shared_ptr<ChArchiveIn> archivein;
    switch (outtype) {
        case ArchiveType::BINARY:
            archivein = chrono_types::make_shared<ChArchiveInBinary>(instreamfile);
            break;
        case ArchiveType::JSON:
            archivein = chrono_types::make_shared<ChArchiveInJSON>(instreamfile);
            break;
        case ArchiveType::XML:
            archivein = chrono_types::make_shared<ChArchiveInXML>(instreamfile);
            break;
    };

    ChSystemNSC system;
    *archivein >> CHNVP(system);

    // Simulation loop
    for (int step = 0; step < step_num; ++step) {
        system.DoStepDynamics(timestep);
    }

    state_after_archive = chrono_types::make_shared<ChState>(system.GetNumCoordsPosLevel(), &system);
    auto state_delta_dummy = chrono_types::make_shared<ChStateDelta>(system.GetNumCoordsVelLevel(), &system);
    double time_dummy;
    system.StateGather(*state_after_archive, *state_delta_dummy, time_dummy);

    ASSERT_EQ(state_before_archive->size(), state_after_archive->size());

    for (auto i = 0; i < state_before_archive->size(); ++i) {
        ASSERT_NEAR(state_before_archive->data()[i], state_after_archive->data()[i], ABS_ERR);
    }
}

TEST(ChArchiveJSON, Pendulum) {
    if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
        std::cout << "Error creating directory " << out_dir << std::endl;
        return;
    }

    double timestep = 0.01;
    int step_num = 2000;

    std::shared_ptr<ChState> state_before_archive;
    std::shared_ptr<ChState> state_after_archive;

    {
        ChSystemNSC system;
        system.SetGravitationalAcceleration(ChVector3d(0.0, -9.81, 0.0));

        auto floor = chrono_types::make_shared<ChBody>();
        floor->SetFixed(true);
        floor->SetName("floor");
        floor->SetTag(100);
        system.Add(floor);

        auto moving_body = chrono_types::make_shared<ChBody>();
        moving_body->SetPos(ChVector3d(1.0, -1.0, 1.0));
        moving_body->SetName("moving_body");
        moving_body->SetTag(101);
        system.Add(moving_body);

        std::ofstream mfileo(out_dir + "ChArchiveJSON_Pendulum.json");
        ChArchiveOutJSON archive_out(mfileo);
        archive_out << CHNVP(system);

        // Simulation loop
        for (int step = 0; step < step_num; ++step) {
            system.DoStepDynamics(timestep);
        }

        state_before_archive = chrono_types::make_shared<ChState>(system.GetNumCoordsPosLevel(), &system);
        auto state_delta_dummy = chrono_types::make_shared<ChStateDelta>(system.GetNumCoordsVelLevel(), &system);
        double time_dummy;
        system.StateGather(*state_before_archive, *state_delta_dummy, time_dummy);
    }

    std::ifstream mfilei(out_dir + "ChArchiveJSON_Pendulum.json");
    ChArchiveInJSON archive_in(mfilei);
    archive_in.TryTolerateMissingTokens(true);

    ChSystemNSC system;
    archive_in >> CHNVP(system);

    // Simulation loop
    for (int step = 0; step < step_num; ++step) {
        system.DoStepDynamics(timestep);
    }

    state_after_archive = chrono_types::make_shared<ChState>(system.GetNumCoordsPosLevel(), &system);
    auto state_delta_dummy = chrono_types::make_shared<ChStateDelta>(system.GetNumCoordsVelLevel(), &system);
    double time_dummy;
    system.StateGather(*state_after_archive, *state_delta_dummy, time_dummy);

    ASSERT_EQ(state_before_archive->size(), state_after_archive->size());

    for (auto i = 0; i < state_before_archive->size(); ++i) {
        ASSERT_NEAR(state_before_archive->data()[i], state_after_archive->data()[i], ABS_ERR);
    }
}

TEST(ChArchiveJSON, Fourbar) {
    create_test(assemble_fourbar, ArchiveType::JSON);
}

TEST(ChArchiveJSON, PendulumVisual) {
    create_test(assemble_pendulum_visual, ArchiveType::JSON);
}

TEST(ChArchiveJSON, Gears) {
    create_test(assemble_gear_and_pulleys, ArchiveType::JSON);
}

TEST(ChArchiveJSON, Spring) {
    create_test(assemble_spring, ArchiveType::JSON);
}

TEST(ChArchiveXML, Fourbar) {
    create_test(assemble_fourbar, ArchiveType::XML);
}

TEST(ChArchiveBinary, Fourbar) {
    create_test(assemble_fourbar, ArchiveType::BINARY);
}

TEST(ChArchiveJSON, Solver) {
    if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
        std::cout << "Error creating directory " << out_dir << std::endl;
        return;
    }

    std::string outputfile = std::string(::testing::UnitTest::GetInstance()->current_test_suite()->name()) + "_" +
                             std::string(::testing::UnitTest::GetInstance()->current_test_info()->name());

    outputfile = out_dir + outputfile;

    {
        ChSolverPSOR* solverPSOR_ptr = new ChSolverPSOR();
        // ChIterativeSolverVI* solverISVI_ptr = solverPSOR_ptr;
        // ChIterativeSolver* solverIS_ptr = solverPSOR_ptr;
        // ChSolverVI* solverVI_ptr = solverPSOR_ptr;
        ChSolver* solverBase_ptr = solverPSOR_ptr;

        solverPSOR_ptr->GetType();
        solverBase_ptr->GetType();

        // std::cout << "solverPSOR_ptr : " << solverPSOR_ptr << std::endl;
        // std::cout << "solverISVI_ptr : " << solverISVI_ptr << std::endl;
        // std::cout << "solverIS_ptr   : " << solverIS_ptr << std::endl;
        // std::cout << "solverVI_ptr   : " << solverVI_ptr << std::endl;
        // std::cout << "solverBase_ptr : " << solverBase_ptr << std::endl;

        std::ofstream mfileo(outputfile + ".json");
        ChArchiveOutJSON archive_out(mfileo);

        archive_out << CHNVP(solverBase_ptr);

        delete solverPSOR_ptr;
    }

    std::ifstream mfilei(outputfile + ".json");
    ChArchiveInJSON archive_in(mfilei);
    ChSolver* solverBase_ptr;
    archive_in >> CHNVP(solverBase_ptr);

    ChSolverPSOR* solverPSOR_ptr = dynamic_cast<ChSolverPSOR*>(solverBase_ptr);

    ASSERT_EQ(solverPSOR_ptr->GetType(), solverBase_ptr->GetType());
}

TEST(ChArchiveJSON, nullpointers) {
    if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
        std::cout << "Error creating directory " << out_dir << std::endl;
        return;
    }

    std::string outputfile = std::string(::testing::UnitTest::GetInstance()->current_test_suite()->name()) + "_" +
                             std::string(::testing::UnitTest::GetInstance()->current_test_info()->name());

    outputfile = out_dir + outputfile;

    {
        std::ofstream mfileo(outputfile + ".json");
        ChArchiveOutJSON archive_out(mfileo);
        archive_out.SetUseGetTagAsID(true);

        ChVector3d* chvector_nullptr = nullptr;
        archive_out << CHNVP(chvector_nullptr);

        ChSolver* chsolver_nullptr = nullptr;
        archive_out << CHNVP(chsolver_nullptr);
    }

    std::ifstream mfilei(outputfile + ".json");
    ChArchiveInJSON archive_in(mfilei);

    ChVector3d* chvector_nullptr;
    ChSolver* chsolver_nullptr;

    archive_in >> CHNVP(chvector_nullptr);
    archive_in >> CHNVP(chsolver_nullptr);

    ASSERT_EQ(chvector_nullptr, nullptr);
    ASSERT_EQ(chsolver_nullptr, nullptr);
}

//
////TEST(ChArchive, shaft_JSON){
// int main(){
//
//
//
//
//     double timestep = 0.01;
//     int step_num = 200;
//
//     double shaft0_pos_before_archive;
//     double shaft1_posdt_before_archive;
//
//     {
//         ChSystemNSC system;
//
//         // Create shaft A, with applied torque
//         auto shaftA = chrono_types::make_shared<ChShaft>();
//         shaftA->SetInertia(0.5);
//         shaftA->SetAppliedLoad(10);
//         system.Add(shaftA);
//
//         // Create shaft B
//         auto shaftB = chrono_types::make_shared<ChShaft>();
//         shaftB->SetInertia(0.5);
//         system.Add(shaftB);
//
//         // Create shaft C, that will be fixed (to be used as truss of epicycloidal reducer)
//         auto shaftC = chrono_types::make_shared<ChShaft>();
//         shaftC->SetFixed(true);
//         system.Add(shaftC);
//
//         // Create a ChShaftsPlanetary, that represents a simplified model
//         // of a planetary gear between THREE ChShaft objects (ex.: a car differential)
//         // An epicycloidal reducer is a special type of planetary gear.
//         auto planetaryBAC = chrono_types::make_shared<ChShaftsPlanetary>();
//         planetaryBAC->Initialize(shaftB, shaftA, shaftC);  // output, carrier, fixed
//
//         // We can set the ratios of the planetary using a simplified formula, for the
//         // so called 'Willis' case. Imagine we hold fixed the carrier (shaft B in epic. reducers),
//         // and leave free the truss C (the outer gear with inner teeth in our reducer); which is
//         // the transmission ratio t0 that we get? It is simply t0=-Za/Zc, with Z = num of teeth of gears.
//         // So just use the following to set all the three ratios automatically:
//         double t0 = -50.0 / 100.0;  // suppose, in the reducer, that pinion A has 50 teeth and truss has 100 inner
//         teeth. planetaryBAC->SetTransmissionRatioOrdinary(t0); system.Add(planetaryBAC);
//
//         // Now, let's make a shaft D, that is fixed, and used for the right side
//         // of a clutch (so the clutch will act as a brake).
//         auto shaftD = chrono_types::make_shared<ChShaft>();
//         shaftD->SetFixed(true);
//         system.Add(shaftD);
//
//         // Make the brake. It is, in fact a clutch between shafts B and D, where
//         // D is fixed as a truss, so the clutch will operate as a brake.
//         auto clutchBD = chrono_types::make_shared<ChShaftsClutch>();
//         clutchBD->Initialize(shaftB, shaftD);
//         clutchBD->SetTorqueLimit(60);
//         system.Add(clutchBD);
//
//         std::ofstream mfileo("ChArchiveJSON_shafts_out.json");
//         ChArchiveOutJSON archive_out(mfileo);
//         archive_out << CHNVP(system);
//
//
//         system.Update();
//         // Simulation loop
//         for (int step = 0; step<step_num; ++step) {
//             system.DoStepDynamics(timestep);
//         }
//
//         shaft0_pos_before_archive = system.GetShafts()[0]->GetPos();
//         shaft1_posdt_before_archive = system.GetShafts()[1]->GetPosDt();
//
//     }
//
//     std::ifstream mfilei("ChArchiveJSON_shafts_out.json");
//     ChArchiveInJSON archive_in(mfilei);
//     ChSystemNSC system;
//     archive_in >> CHNVP(system);
//
//
//     // Simulation loop
//     for (int step = 0; step<step_num; ++step) {
//         system.DoStepDynamics(timestep);
//     }
//
//     double shaft0_pos_after_archive = system.GetShafts()[0]->GetPos();
//     double shaft1_posdt_after_archive = system.GetShafts()[1]->GetPosDt();
//
//     //ASSERT_NEAR(shaft0_pos_before_archive, shaft0_pos_after_archive, ABS_ERR);
//     //ASSERT_NEAR(shaft1_posdt_before_archive, shaft1_posdt_after_archive, ABS_ERR);
//
// }

TEST(ChArchiveJSON, ChVectorDynamicTest) {
    if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
        std::cout << "Error creating directory " << out_dir << std::endl;
        return;
    }

    std::string outputfile = std::string(::testing::UnitTest::GetInstance()->current_test_suite()->name()) + "_" +
                             std::string(::testing::UnitTest::GetInstance()->current_test_info()->name()) +
                             std::string(".json");

    outputfile = out_dir + outputfile;

    ChVectorDynamic<> myVect_before;
    {
        ChVectorDynamic<> myVect;
        myVect.resize(3);
        myVect[0] = 1.0;
        myVect[1] = 2.0;
        myVect[2] = 3.0;
        myVect_before = myVect;

        std::ofstream mfileo(outputfile);
        ChArchiveOutJSON archive_out(mfileo);
        archive_out << CHNVP(myVect);
    }

    std::ifstream mfilei(outputfile);
    ChArchiveInJSON archive_in(mfilei);
    ChVectorDynamic<> myVect;
    archive_in >> CHNVP(myVect);

    ASSERT_DOUBLE_EQ(myVect_before.x(), myVect.x());
    ASSERT_DOUBLE_EQ(myVect_before.y(), myVect.y());
    ASSERT_DOUBLE_EQ(myVect_before.z(), myVect.z());
}

namespace {

class MigrationAgeFilter : public ChMigrationFilter {
  public:
    MigrationAgeFilter(int minimum, int maximum) : minimum(minimum), maximum(maximum) {}
    bool TestIsInside(int age) const { return age >= minimum && age <= maximum; }

  private:
    int minimum;
    int maximum;
};

class MigrationEmployee {
  public:
    MigrationEmployee(int age = 0, int tag = -1) : age(age), tag(tag) {}

    void ArchiveOut(ChArchiveOut& archive_out) {
        archive_out << CHNVP(age);
        archive_out << CHNVP(tag);
    }
    void ArchiveIn(ChArchiveIn& archive_in) {
        archive_in >> CHNVP(age);
        archive_in >> CHNVP(tag);
    }

    bool TestMigrationFilter(ChMigrationFilter& filter) {
        if (auto age_filter = dynamic_cast<MigrationAgeFilter*>(&filter))
            return age_filter->TestIsInside(age);
        return true;
    }

    int GetTag() const { return tag; }
    void SetTag(int value) { tag = value; }

    int age;
    int tag;
};

class MigrationOffice {
  public:
    MigrationOffice(int tag = 0) : tag(tag) {}

    void AddEmployee(std::shared_ptr<MigrationEmployee> employee) {
        employees.push_back(std::move(employee));
        ++add_count;
    }
    void RemoveEmployee(std::shared_ptr<MigrationEmployee> employee) {
        auto found = std::find(employees.begin(), employees.end(), employee);
        if (found != employees.end()) {
            employees.erase(found);
            ++remove_count;
        }
    }

    void ArchiveOut(ChArchiveOut& archive_out) {
        archive_out << CHNVP(employees, "employees", NVP_MIGRATION, CH_MIGRATION_MEMBER(RemoveEmployee));
    }
    void ArchiveIn(ChArchiveIn& archive_in) {
        archive_in >> CHNVP(employees, "employees", NVP_MIGRATION, CH_MIGRATION_MEMBER(AddEmployee));
    }

    int GetTag() const { return tag; }
    void SetTag(int value) { tag = value; }

    int tag;
    int add_count = 0;
    int remove_count = 0;
    std::vector<std::shared_ptr<MigrationEmployee>> employees;
};

class MigrationGroup {
  public:
    void ArchiveOut(ChArchiveOut& archive_out) {
        archive_out << CHNVP(offices, "offices", NVP_MIGRATION_TRAVERSE);
    }
    void ArchiveIn(ChArchiveIn& archive_in) {
        archive_in >> CHNVP(offices, "offices", NVP_MIGRATION_TRAVERSE);
    }

    std::vector<std::shared_ptr<MigrationOffice>> offices;
};

std::vector<int> EmployeeTags(const MigrationOffice& office) {
    std::vector<int> tags;
    for (const auto& employee : office.employees)
        tags.push_back(employee->GetTag());
    return tags;
}

template <class OutArchive, class InArchive>
void TestOfficeMigration() {
    MigrationOffice source(10);
    MigrationOffice destination(10);
    auto employee20 = std::make_shared<MigrationEmployee>(20, 20);
    auto employee27 = std::make_shared<MigrationEmployee>(27, 27);
    auto employee35 = std::make_shared<MigrationEmployee>(35, 35);
    auto employee99 = std::make_shared<MigrationEmployee>(99, 99);
    std::weak_ptr<MigrationEmployee> discarded = employee99;
    source.AddEmployee(employee20);
    source.AddEmployee(employee27);
    source.AddEmployee(employee35);
    source.AddEmployee(employee99);
    destination.AddEmployee(std::make_shared<MigrationEmployee>(50, 50));

    std::stringstream buffer;
    MigrationAgeFilter in_source(0, 30);
    MigrationAgeFilter in_destination(25, 90);
    {
        OutArchive archive_out(buffer);
        archive_out.SetFilterIsInSource(in_source);
        archive_out.SetFilterIsInDestination(in_destination);
        archive_out.MigrateOut(source, "office");
    }
    EXPECT_EQ(EmployeeTags(source), (std::vector<int>{20, 27}));
    EXPECT_EQ(source.remove_count, 2);
    employee99.reset();
    EXPECT_TRUE(discarded.expired());

    {
        InArchive archive_in(buffer);
        archive_in.MigrateIn(destination, "office");
    }
    EXPECT_EQ(EmployeeTags(destination), (std::vector<int>{50, 27, 35}));
    EXPECT_EQ(destination.add_count, 3);
    EXPECT_EQ(destination.employees[1]->age, 27);
    EXPECT_EQ(destination.employees[2]->age, 35);

    buffer.seekg(0);
    {
        InArchive archive_in(buffer);
        archive_in.MigrateIn(destination, "office");
    }
    EXPECT_EQ(EmployeeTags(destination), (std::vector<int>{50, 27, 35}));
    EXPECT_EQ(destination.add_count, 3);
}

template <class OutArchive, class InArchive>
void TestNestedMigration() {
    MigrationGroup source;
    MigrationGroup destination;
    source.offices.push_back(std::make_shared<MigrationOffice>(11));
    destination.offices.push_back(std::make_shared<MigrationOffice>(11));
    source.offices[0]->AddEmployee(std::make_shared<MigrationEmployee>(20, 20));
    source.offices[0]->AddEmployee(std::make_shared<MigrationEmployee>(40, 40));

    std::stringstream buffer;
    MigrationAgeFilter in_source(0, 30);
    MigrationAgeFilter in_destination(25, 90);
    {
        OutArchive archive_out(buffer);
        archive_out.SetFilterIsInSource(in_source);
        archive_out.SetFilterIsInDestination(in_destination);
        archive_out.MigrateOut(source, "group");
    }
    {
        InArchive archive_in(buffer);
        archive_in.MigrateIn(destination, "group");
    }
    EXPECT_EQ(EmployeeTags(*source.offices[0]), (std::vector<int>{20}));
    EXPECT_EQ(EmployeeTags(*destination.offices[0]), (std::vector<int>{40}));
}

class MigrationNode {
  public:
    MigrationNode(int value = 0, int tag = -1) : value(value), tag(tag) {}
    void ArchiveOut(ChArchiveOut& archive_out) { archive_out << CHNVP(value) << CHNVP(tag); }
    void ArchiveIn(ChArchiveIn& archive_in) { archive_in >> CHNVP(value) >> CHNVP(tag); }
    int GetTag() const { return tag; }
    void SetTag(int new_tag) { tag = new_tag; }

    int value;
    int tag;
};

class MigrationReference {
  public:
    void ArchiveOut(ChArchiveOut& archive_out) { archive_out << CHNVP(raw) << CHNVP(shared); }
    void ArchiveIn(ChArchiveIn& archive_in) { archive_in >> CHNVP(raw) >> CHNVP(shared); }

    MigrationNode* raw = nullptr;
    std::shared_ptr<MigrationNode> shared;
};

class MigrationReferenceOffice {
  public:
    void ArchiveOut(ChArchiveOut& archive_out) {
        archive_out << CHNVP(references, "references", NVP_MIGRATION);
    }
    void ArchiveIn(ChArchiveIn& archive_in) { archive_in >> CHNVP(references, "references", NVP_MIGRATION); }
    int GetTag() const { return 12; }

    std::vector<std::shared_ptr<MigrationReference>> references;
};

template <class OutArchive, class InArchive>
void TestExternalMigrationReferences() {
    MigrationReferenceOffice source;
    MigrationReferenceOffice destination;
    auto source_node = std::make_shared<MigrationNode>(42, 200);
    auto source_reference = std::make_shared<MigrationReference>();
    source_reference->raw = source_node.get();
    source_reference->shared = source_node;
    source.references.push_back(source_reference);
    auto destination_node = std::make_shared<MigrationNode>(7, 200);

    std::stringstream buffer;
    {
        OutArchive archive_out(buffer);
        archive_out.ExternalTags().insert(200);
        archive_out.MigrateOut(source, "references");
    }
    EXPECT_EQ(source.references.size(), 1u);
    {
        InArchive archive_in(buffer);
        archive_in.RebindExternalPointer(destination_node, 200);
        archive_in.RebindExternalPointer(destination_node.get(), 200);
        archive_in.MigrateIn(destination, "references");
    }
    ASSERT_EQ(destination.references.size(), 1u);
    EXPECT_EQ(destination.references[0]->raw, destination_node.get());
    EXPECT_EQ(destination.references[0]->shared, destination_node);
    EXPECT_EQ(destination_node->value, 7);
    EXPECT_EQ(destination_node.use_count(), 2);
}

}  // namespace

TEST(ChArchiveMigration, JSONOffice) {
    TestOfficeMigration<ChArchiveOutJSON, ChArchiveInJSON>();
}

TEST(ChArchiveMigration, XMLOffice) {
    TestOfficeMigration<ChArchiveOutXML, ChArchiveInXML>();
}

TEST(ChArchiveMigration, BinaryOffice) {
    TestOfficeMigration<ChArchiveOutBinary, ChArchiveInBinary>();
}

TEST(ChArchiveMigration, JSONNestedTraversal) {
    TestNestedMigration<ChArchiveOutJSON, ChArchiveInJSON>();
}

TEST(ChArchiveMigration, XMLNestedTraversal) {
    TestNestedMigration<ChArchiveOutXML, ChArchiveInXML>();
}

TEST(ChArchiveMigration, BinaryNestedTraversal) {
    TestNestedMigration<ChArchiveOutBinary, ChArchiveInBinary>();
}

TEST(ChArchiveMigration, JSONExternalReferences) {
    TestExternalMigrationReferences<ChArchiveOutJSON, ChArchiveInJSON>();
}

TEST(ChArchiveMigration, XMLExternalReferences) {
    TestExternalMigrationReferences<ChArchiveOutXML, ChArchiveInXML>();
}

TEST(ChArchiveMigration, BinaryExternalReferences) {
    TestExternalMigrationReferences<ChArchiveOutBinary, ChArchiveInBinary>();
}

TEST(ChArchiveMigration, JSONSystemBodies) {
    ChSystemNSC source;
    ChSystemNSC destination;
    const std::vector<ChVector3d> positions = {ChVector3d(-0.5, 0, 0), ChVector3d(0.5, 0, 0),
                                                ChVector3d(1.5, 0, 0), ChVector3d(1.75, 0, 0),
                                                ChVector3d(3.0, 0, 0), ChVector3d(4.0, 0, 0)};
    for (size_t i = 0; i < positions.size(); ++i) {
        auto body = chrono_types::make_shared<ChBody>();
        body->SetPos(positions[i]);
        body->SetTag(static_cast<int>(i + 1));
        source.AddBody(body);
    }

    auto migrating_link = chrono_types::make_shared<ChLinkMateRevolute>();
    migrating_link->SetTag(11);
    migrating_link->Initialize(source.GetBodies()[2], source.GetBodies()[3], ChFrame<>(positions[2]));
    source.AddLink(migrating_link);
    auto retained_link = chrono_types::make_shared<ChLinkMateRevolute>();
    retained_link->SetTag(12);
    retained_link->Initialize(source.GetBodies()[0], source.GetBodies()[1], ChFrame<>(positions[0]));
    source.AddLink(retained_link);
    auto discarded_link = chrono_types::make_shared<ChLinkMateRevolute>();
    discarded_link->SetTag(13);
    discarded_link->Initialize(source.GetBodies()[4], source.GetBodies()[5], ChFrame<>(positions[4]));
    source.AddLink(discarded_link);

    ChAABB source_aabb(ChVector3d(-1, -1, -1), ChVector3d(1, 1, 1));
    ChAABB destination_aabb(ChVector3d(0, -1, -1), ChVector3d(2, 1, 1));
    ChOverlapTestAABB source_overlap(source_aabb);
    ChOverlapTestAABB destination_overlap(destination_aabb);
    ChFilterIsInsideShape in_source(source_overlap);
    ChFilterIsInsideShape in_destination(destination_overlap);

    std::stringstream buffer;
    {
        ChArchiveOutJSON archive_out(buffer);
        archive_out.SetFilterIsInSource(in_source);
        archive_out.SetFilterIsInDestination(in_destination);
        archive_out.MigrateOut(source, "system");
    }
    source.Setup();
    {
        ChArchiveInJSON archive_in(buffer);
        archive_in.MigrateIn(destination, "system");
    }

    ASSERT_EQ(source.GetBodies().size(), 2u);
    ASSERT_EQ(destination.GetBodies().size(), 3u);
    ASSERT_EQ(source.GetLinks().size(), 1u);
    ASSERT_EQ(destination.GetLinks().size(), 1u);
    EXPECT_EQ(source.GetLinks()[0]->GetTag(), 12);
    EXPECT_EQ(destination.GetLinks()[0]->GetTag(), 11);
    EXPECT_EQ(source.GetBodies()[0]->GetTag(), 1);
    EXPECT_EQ(source.GetBodies()[1]->GetTag(), 2);
    EXPECT_EQ(destination.GetBodies()[0]->GetTag(), 2);
    EXPECT_EQ(destination.GetBodies()[1]->GetTag(), 3);
    EXPECT_EQ(destination.GetBodies()[2]->GetTag(), 4);
    EXPECT_EQ(destination.GetBodies()[0]->GetSystem(), &destination);
    EXPECT_EQ(destination.GetBodies()[1]->GetSystem(), &destination);
    EXPECT_EQ(destination.GetBodies()[2]->GetSystem(), &destination);
    auto received_link = std::dynamic_pointer_cast<ChLinkMateRevolute>(destination.GetLinks()[0]);
    ASSERT_NE(received_link, nullptr);
    EXPECT_EQ(received_link->GetBody1(), destination.GetBodies()[1].get());
    EXPECT_EQ(received_link->GetBody2(), destination.GetBodies()[2].get());
    EXPECT_EQ(source.GetNumCoordsPosLevel(), 14u);
    EXPECT_EQ(destination.GetNumCoordsPosLevel(), 21u);
}
