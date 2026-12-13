// Force-included (/FI) into every Qt source of the wizard (same shim as src/panel). Qt 6.5's qcompilerdetection.h expands
// QT_MAKE_CHECKED_ARRAY_ITERATOR to stdext::make_checked_array_iterator for every MSVC, but the
// VS 2026 standard library (_MSVC_STL_VERSION 145) removed those non-standard helpers. Provide
// pass-through replacements so the Qt 6.5 headers keep compiling; newer Qt versions do not need this.
#pragma once
#if defined(__cplusplus) && defined(_MSC_VER)
#include <cstddef>
#if defined(_MSVC_STL_VERSION) && _MSVC_STL_VERSION >= 145
namespace stdext {
template <class Ptr> constexpr Ptr make_checked_array_iterator(Ptr p, std::size_t /*size*/, std::size_t /*index*/ = 0) { return p; }
template <class Ptr> constexpr Ptr make_unchecked_array_iterator(Ptr p) { return p; }
} // namespace stdext
#endif
#endif
