#ifndef REFLECTION_H
#define REFLECTION_H

#include "class_factory.h"
#include <iostream>
#include <string>
#include <string_view>
#include <tuple>

namespace vernon {

struct Range {
    constexpr Range() : left(0.0), right(0.0) {}
    constexpr Range(float a, float b) : left(a), right(b) {}
    float left, right;
};

// template<typename...Args>
// struct OptionList {
//    constexpr OptionList(Args... args) : left(a), right(b) {}
//    std::tuple<Es...> elem;
//    static constexpr size_t size = sizeof...(Es);
//    constexpr ElemList(Es... e) : elem{e...} {}
//};

enum ItemProperty { SERIALIZABLE };
template <typename T> struct TypeInfo;

namespace reflection {

#define STR(s) #s

#define ENABLE_ALL_REFLECTION(c) friend struct vernon::TypeInfo<c>;

#define BASE_CLASS(c) vernon::reflection::Base<c>

#define VIRTUAL_BASE(c) vernon::reflection::Base<c, true>

#if defined(__linux__)
#define CLASS_REFLECTION(st) template <> struct TypeInfo<st> : vernon::reflection::TypeInfoBase < st
#else
#define CLASS_REFLECTION(st) template <> struct vernon::TypeInfo<st> : vernon::reflection::TypeInfoBase < st
#endif

#define INHERIT(...) , __VA_ARGS__

#define FIELD_BEGIN(st)                                                                                                \
    > {                                                                                                                \
        static constexpr std::string_view name = #st;                                                                  \
        static constexpr vernon::reflection::FieldList fields = {

#define FIELD_BEGIN_AND_SET_NAME(st, cls_name)                                                                         \
    > {                                                                                                                \
        static constexpr std::string_view name = cls_name;                                                             \
        static constexpr vernon::reflection::FieldList fields = {

#define PROPERTY(name, value) vernon::reflection::Property(name, value)

#define FIELD(x, c, ...) vernon::reflection::Field{#x, &c::x, vernon::reflection::PropertyList{__VA_ARGS__}},

#define FIELD_END                                                                                                      \
    }                                                                                                                  \
    ;

#define REGISTER_TO_FC(factory, category)                                                                              \
    struct RegisterHelper {                                                                                            \
        RegisterHelper() { vernon::factory::instance().registerClassToCategory(cname, name, construct); }              \
    };                                                                                                                 \
    static RegisterHelper type_register;                                                                               \
    static constexpr std::string_view fname = #factory;                                                                \
    static constexpr std::string_view cname = category;

#define REGISTER_TO_F(factory)                                                                                         \
    struct RegisterHelper {                                                                                            \
        RegisterHelper() { vernon::factory::instance().registerClass(name, construct); }                               \
    };                                                                                                                 \
    static RegisterHelper type_register;                                                                               \
    static constexpr std::string_view fname = #factory;

#define CLASS_REFLECTION_END                                                                                           \
    }                                                                                                                  \
    ;

#define CLASS_REGISTER(c) vernon::TypeInfo<c>::RegisterHelper vernon::TypeInfo<c>::type_register;

template <typename L, typename Func, typename R> constexpr auto Acc(const L &, Func &&, R r, std::index_sequence<>) {
    return r;
}

template <typename L, typename Func, typename R, std::size_t N0, std::size_t... Ns>
constexpr auto Acc(const L &l, Func &&f, R r, std::index_sequence<N0, Ns...>) {
    return Acc(l, std::forward<Func>(f), f(std::move(r), l.template get<N0>()), std::index_sequence<Ns...>{});
}

template <typename... Es> struct ElemList {
    std::tuple<Es...> elem;
    static constexpr size_t size = sizeof...(Es);
    constexpr ElemList(Es... e) : elem{e...} {}
    template <typename Init, typename Func> constexpr auto accumulate(Init init, Func &&func) const {
        return Acc(*this, std::forward<Func>(func), std::move(init), std::make_index_sequence<size>{});
    }
    template <typename Func> constexpr void forEach(Func &&func) const {
        accumulate(0, [&](auto, const auto &field) {
            std::forward<Func>(func)(field);
            return 0;
        });
    }
    template <typename E> constexpr auto push(E e) const {
        return std::apply([e](auto... es) { return ElemList<Es..., E>{es..., e}; }, elem);
    }
    template <typename E> constexpr auto insert(E e) const {
        using DE = std::decay_t<E>;
        if constexpr ((std::is_same_v<Es, DE> || ...)) {
            return *this;
        } else {
            return push(e);
        }
    }
    template <size_t N0> constexpr auto &get() const { return std::get<N0>(elem); }
    template <typename T, size_t N0> constexpr void set(T value) const { std::get<N0>(elem) = value; }
};

template <std::size_t D, typename T, typename R, typename F> constexpr auto DFS_Acc(T t, F &&f, R r) {
    return t.bases.accumulate(std::move(r), [&](auto r, auto b) {
        if constexpr (b.is_virtual_inheritance)
            return DFS_Acc<D + 1>(b.info, std::forward<F>(f), std::move(r));
        else
            return DFS_Acc<D + 1>(b.info, std::forward<F>(f), std::forward<F>(f)(std::move(r), b.info, D + 1));
    });
}

template <typename T, typename U, typename F> constexpr void forEachNonVirtualVar(T, U &&u, F &&f) {
    T::fields.forEach([&](auto &&k) {
        using K = std::decay_t<decltype(k)>;
        if constexpr (!K::is_static && !K::is_member_func)
            std::forward<F>(f)(k, std::forward<U>(u).*(k.value));
    });
    T::bases.forEach([&](auto b) {
        if constexpr (!b.is_virtual_inheritance)
            forEachNonVirtualVar(b.info, b.info.Forward(std::forward<U>(u)), std::forward<F>(f));
    });
}

template <typename T, typename F> constexpr void forEachNonVirtualMember(T, F &&f) {
    T::fields.forEach([&](auto &&k) {
        using K = std::decay_t<decltype(k)>;
        std::forward<F>(f)(k);
    });
    T::bases.forEach([&](auto b) {
        if constexpr (!b.is_virtual_inheritance)
            forEachNonVirtualMember(b.info, std::forward<F>(f));
    });
}

template <typename T> struct KeyValue {
    constexpr KeyValue(std::string_view &&key, T v) : name(key), value(v) {}
    std::string_view name = "";
    T value;
};

template <typename P> struct Property : KeyValue<P> {
    constexpr Property(std::string_view &&key, P v) : KeyValue<P>(std::forward<std::string_view>(key), v) {}
};

template <typename... Ps> struct PropertyList : ElemList<Ps...> {
    constexpr PropertyList(Ps... p) : ElemList<Ps...>(p...) {}
};

template <typename T, typename PList> struct Field : KeyValue<T> {
    constexpr Field(std::string_view &&name, T v, PList pl = {})
        : KeyValue<T>(std::forward<std::string_view>(name), v), property_list(pl) {}
    template <typename U> constexpr bool isSame(U) { return std::is_same_v<T, U>; }
    static const bool is_member_func = std::is_member_function_pointer_v<T>;
    static const bool is_member_var = std::is_member_object_pointer_v<T>;
    static const bool is_static = !std::is_member_pointer_v<T>;
    PList property_list = {};
};

template <typename... Bs> struct BaseList : ElemList<Bs...> {
    constexpr BaseList(Bs... b) : ElemList<Bs...>{b...} {}
};

template <typename... Fs> struct FieldList : ElemList<Fs...> {
    constexpr FieldList(Fs... f) : ElemList<Fs...>{f...} {}
};

template <typename T, bool virtual_inheritance = false> struct Base {
    static constexpr bool is_virtual_inheritance = virtual_inheritance;
    static constexpr auto info = TypeInfo<T>{};
};

template <typename T, typename... Bases> struct TypeInfoBase {
    static constexpr BaseList bases = {Bases{}...};
    static constexpr void *construct() { return new T(); }
    template <class U> static constexpr auto &&Forward(U &&derived) {
        if constexpr (std::is_same_v<std::decay_t<U>, U>)
            return static_cast<T &&>(derived); // right
        else if constexpr (std::is_same_v<std::decay_t<U> &, U>)
            return static_cast<T &>(derived); // left
        else
            return static_cast<const std::decay_t<U> &>(derived); // std::is_same_v<const std::decay_t<U>&, U>
    }
    static constexpr auto getVirtualBases() {
        return bases.accumulate(ElemList<>{}, [](auto acc, auto base) {
            auto concat = base.info.getVirtualBases().accumulate(acc, [](auto acc, auto b) { return acc.insert(b); });
            if constexpr (!base.is_virtual_inheritance) {
                return concat;
            } else {
                return concat.insert(base.info);
            }
        });
    }
    template <typename R, typename F> static constexpr auto DFSAcc(R r, F &&f) {
        return DFS_Acc<0>(
            TypeInfo<T>{}, std::forward<F>(f),
            getVirtualBases().accumulate(std::forward<F>(f)(std::move(r), TypeInfo<T>{}, 0),
                                         [&](auto acc, auto vb) { return std::forward<F>(f)(std::move(acc), vb, 1); }));
    }
    template <typename F> static constexpr void DFSForEach(F &&f) {
        DFSAcc(0, [&](auto, auto t, auto d) {
            std::forward<F>(f)(t, d);
            return 0;
        });
    }
    template <typename U, typename Func> static constexpr void forEachVar(U &&obj, Func &&func) {
        getVirtualBases().forEach([&](auto vb) {
            vb.fields.forEach([&](const auto &fld) {
                using Fld = std::decay_t<decltype(fld)>;
                if constexpr (!Fld::is_static && !Fld::is_member_func)
                    std::forward<Func>(func)(fld, std::forward<U>(obj).*(fld.value));
            });
        });
        forEachNonVirtualVar(TypeInfo<T>{}, std::forward<U>(obj), std::forward<Func>(func));
    }
    template <typename Func> static constexpr void forEachMember(Func &&func) {
        getVirtualBases().forEach([&](auto vb) {
            vb.fields.forEach([&](const auto &fld) {
                using Fld = std::decay_t<decltype(fld)>;
                std::forward<Func>(func)(fld);
            });
        });
        forEachNonVirtualMember(TypeInfo<T>{}, std::forward<Func>(func));
    }
    static constexpr bool isMember(std::string_view &&name) {
        bool exist = false;
        forEachMember([&](auto field) {
            if (field.name == name)
                exist |= true;
        });
        return exist;
    }
    template <typename U, typename R> static constexpr void getValue(std::string_view &&name, U &&obj, R &val) {
        forEachMember([&](auto field) {
            using Fld = std::decay_t<decltype(field)>;
            if constexpr (!Fld::is_static && !Fld::is_member_func) {
                using RetType = std::decay_t<decltype(std::forward<U>(obj).*(field.value))>;
                using RDecay = std::decay_t<R>;
                if constexpr (std::is_same_v<RetType, RDecay>) {
                    if (field.name == name) {
                        val = std::forward<U>(obj).*(field.value);
                    }
                }
            }
        });
    }
    static constexpr bool hasProperty(std::string_view &&vname, std::string_view &&pname) {
        bool v_exist = false;
        bool p_exist = false;
        forEachMember([&](auto field) {
            if (field.name == vname) {
                v_exist |= true;
                field.property_list.forEach([&](auto property) {
                    if (property.name == pname) {
                        p_exist |= true;
                    }
                });
            }
        });
        return v_exist & p_exist;
    }
    template <typename R>
    static constexpr void getProperty(std::string_view &&vname, std::string_view &&pname, R &val) {
        forEachMember([&](auto field) {
            if (field.name == vname) {
                field.property_list.forEach([&](auto property) {
                    using RetType = std::decay_t<decltype(property.value)>;
                    using RDecay = std::decay_t<R>;
                    std::cout << "p type=" << typeid(RetType).name() << std::endl;
                    std::cout << "r type=" << typeid(RDecay).name() << std::endl;
                    if constexpr (std::is_same_v<RetType, RDecay>) {
                        if (property.name == pname) {
                            val = property.value;
                        }
                    }
                });
            }
        });
    }
};

} // namespace reflection
} // namespace vernon
#endif
