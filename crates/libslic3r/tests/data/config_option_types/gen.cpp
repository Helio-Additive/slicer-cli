// R1036: the option classes' static_type / type / scalar_type, the nil values, ConfigOptionBoolsTempl::get_at,
// ConfigOptionEnum<T>::from_string, ConfigOptionDef::set_default_value / get_default_value and ConfigDef::add /
// add_nullable (Config.hpp 385-2264, Config.cpp 332-349) from the pinned engine, one "name values" line each.
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "libslic3r/Config.hpp"
#include "libslic3r/PrintConfig.hpp"

using namespace Slic3r;

static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
struct TestDef : public ConfigDef { using ConfigDef::add; using ConfigDef::add_nullable; };
// scalar_type() is protected in ConfigOptionVectorBase: read it from a derived class.
template<class T> struct ScalarType : public T { int get() const { return int(this->scalar_type()); } };

template<class T> static void from_string_all(const char *name) {
    std::vector<std::string> keys;
    for (const auto &kv : ConfigOptionEnum<T>::get_enum_values()) keys.push_back(kv.first);
    for (const char *bogus : {"", "bogus", "Aligned", "Rectilinear", "0", "1"}) keys.push_back(bogus);
    for (const std::string &k : keys) {
        T v = T(0);
        bool ok = ConfigOptionEnum<T>::from_string(k, v);
        std::printf("from_string %s '%s' %d %d\n", name, k.c_str(), int(ok), int(v));
    }
}

int main() {
    std::printf("static_type Float %d\n", int(ConfigOptionFloat::static_type()));
    std::printf("static_type Floats %d\n", int(ConfigOptionFloats::static_type()));
    std::printf("static_type FloatsNullable %d\n", int(ConfigOptionFloatsNullable::static_type()));
    std::printf("static_type Int %d\n", int(ConfigOptionInt::static_type()));
    std::printf("static_type Ints %d\n", int(ConfigOptionInts::static_type()));
    std::printf("static_type IntsNullable %d\n", int(ConfigOptionIntsNullable::static_type()));
    std::printf("static_type String %d\n", int(ConfigOptionString::static_type()));
    std::printf("static_type Strings %d\n", int(ConfigOptionStrings::static_type()));
    std::printf("static_type Percent %d\n", int(ConfigOptionPercent::static_type()));
    std::printf("static_type Percents %d\n", int(ConfigOptionPercents::static_type()));
    std::printf("static_type PercentsNullable %d\n", int(ConfigOptionPercentsNullable::static_type()));
    std::printf("static_type FloatOrPercent %d\n", int(ConfigOptionFloatOrPercent::static_type()));
    std::printf("static_type FloatsOrPercents %d\n", int(ConfigOptionFloatsOrPercents::static_type()));
    std::printf("static_type FloatsOrPercentsNullable %d\n", int(ConfigOptionFloatsOrPercentsNullable::static_type()));
    std::printf("static_type Point %d\n", int(ConfigOptionPoint::static_type()));
    std::printf("static_type Points %d\n", int(ConfigOptionPoints::static_type()));
    std::printf("static_type Point3 %d\n", int(ConfigOptionPoint3::static_type()));
    std::printf("static_type PointsGroups %d\n", int(ConfigOptionPointsGroups::static_type()));
    std::printf("static_type IntsGroups %d\n", int(ConfigOptionIntsGroups::static_type()));
    std::printf("static_type Bool %d\n", int(ConfigOptionBool::static_type()));
    std::printf("static_type Bools %d\n", int(ConfigOptionBools::static_type()));
    std::printf("static_type BoolsNullable %d\n", int(ConfigOptionBoolsNullable::static_type()));
    std::printf("static_type Enum %d\n", int(ConfigOptionEnum<InfillPattern>::static_type()));
    std::printf("static_type EnumGeneric %d\n", int(ConfigOptionEnumGeneric::static_type()));
    std::printf("static_type EnumsGeneric %d\n", int(ConfigOptionEnumsGeneric::static_type()));
    std::printf("type Point3 %d\n", int(ConfigOptionPoint3().type()));
    std::printf("type IntsGroups %d\n", int(ConfigOptionIntsGroups().type()));
    std::printf("scalar_type Floats %d\n", ScalarType<ConfigOptionFloats>().get());
    std::printf("scalar_type Ints %d\n", ScalarType<ConfigOptionInts>().get());
    std::printf("scalar_type Strings %d\n", ScalarType<ConfigOptionStrings>().get());
    std::printf("scalar_type Percents %d\n", ScalarType<ConfigOptionPercents>().get());
    std::printf("scalar_type FloatsOrPercents %d\n", ScalarType<ConfigOptionFloatsOrPercents>().get());
    std::printf("scalar_type Points %d\n", ScalarType<ConfigOptionPoints>().get());
    std::printf("scalar_type Bools %d\n", ScalarType<ConfigOptionBools>().get());
    std::printf("scalar_type PointsGroups %d\n", ScalarType<ConfigOptionPointsGroups>().get());
    std::printf("scalar_type IntsGroups %d\n", ScalarType<ConfigOptionIntsGroups>().get());
    std::printf("nil_value Floats %016" PRIx64 "\n", bits(ConfigOptionFloatsNullable::nil_value()));
    std::printf("nil_value Ints %d\n", ConfigOptionIntsNullable::nil_value());
    std::printf("nil_value FloatsOrPercents %016" PRIx64 " %d\n", bits(ConfigOptionFloatsOrPercentsNullable::nil_value().value), int(ConfigOptionFloatsOrPercentsNullable::nil_value().percent));
    std::printf("nil_value Bools %d\n", int(ConfigOptionBoolsNullable::nil_value()));
    {
        ConfigOptionBoolsNullable b; b.values = {1, ConfigOptionBoolsNullable::nil_value(), 0};
        std::printf("get_at BoolsNullable"); for (size_t i = 0; i < 5; ++i) std::printf(" %d", int(static_cast<const ConfigOptionBoolsNullable&>(b).get_at(i))); std::printf("\n");
        ConfigOptionBools c; c.values = {0, 1};
        std::printf("get_at Bools"); for (size_t i = 0; i < 4; ++i) std::printf(" %d", int(static_cast<const ConfigOptionBools&>(c).get_at(i))); std::printf("\n");
    }
    from_string_all<InfillPattern>("InfillPattern");
    from_string_all<SeamPosition>("SeamPosition");
    from_string_all<SupportMaterialStyle>("SupportMaterialStyle");
    {
        ConfigOptionDef def;
        def.set_default_value(new ConfigOptionFloat(2.5));
        std::printf("default_value Float %016" PRIx64 "\n", bits(def.get_default_value<ConfigOptionFloat>()->value));
        def.set_default_value(new ConfigOptionInts({3, 4, 5}));
        std::printf("default_value Ints"); for (int v : def.get_default_value<ConfigOptionInts>()->values) std::printf(" %d", v); std::printf("\n");
    }
    {
        TestDef d;
        ConfigOptionDef *a = d.add("alpha", coFloats);
        std::printf("add alpha %d %d %d\n", int(a->type), int(a->nullable), int(d.has("alpha")));
        ConfigOptionDef *b = d.add_nullable("beta", coBools);
        std::printf("add_nullable beta %d %d %d\n", int(b->type), int(b->nullable), int(d.has("beta")));
        ConfigOptionDef *a2 = d.add("alpha", coInt);
        std::printf("add alpha %d %d %zu\n", int(a2->type), int(a2->nullable), d.options.size());
    }
    return 0;
}
