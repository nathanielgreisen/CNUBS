// Local workaround for QTBUG-149612 (Qt Cocoa table placeholder ownership).
// A synthesized row/cell borrows its parent's accessibility ID. Qt 6.12.0
// incorrectly deletes that ID when replacing the placeholder, invalidating the
// other selected cells during an accessibility scan. Preserve the parent ID in
// the two cleanup paths, without suppressing accessibility or changing Qt on disk.
// Upstream: https://codereview.qt-project.org/c/qt/qtbase/+/765434
#include <QtCore/QVersionNumber>
#include <QtGui/QAccessible>
#include <Foundation/Foundation.h>
#include <objc/runtime.h>
#include <cstring>

namespace {
Ivar roleIvar = nullptr;
ptrdiff_t idOffset = 0;
using Dealloc = void (*)(id, SEL);
using RemoveElements = void (*)(id, SEL, NSArray*);
Dealloc originalDealloc = nullptr;
RemoveElements originalRemoveElements = nullptr;

void guardedDealloc(id element, SEL selector) {
    if (object_getIvar(element, roleIvar) != nil) {
        // This is already being destroyed; zero only its borrowed ID so the
        // original destructor still releases all native arrays normally.
        const QAccessible::Id noId = 0;
        std::memcpy(reinterpret_cast<char*>(element) + idOffset, &noId, sizeof(noId));
    }
    originalDealloc(element, selector);
}

void guardedRemoveElements(id type, SEL selector, NSArray* elements) {
    NSMutableArray* owned = [NSMutableArray arrayWithCapacity:[elements count]];
    for (id element in elements) {
        if (object_getIvar(element, roleIvar) == nil) [owned addObject:element];
    }
    originalRemoveElements(type, selector, owned);
}
}

namespace cnubs {
void installMacAccessibilityWorkaround() {
    const auto version = QVersionNumber::fromString(QString::fromLatin1(qVersion()));
    if (version < QVersionNumber(6, 9, 1) || version > QVersionNumber(6, 12, 0)) return;
    Class type = NSClassFromString(@"QMacAccessibilityElement");
    if (!type) return;
    roleIvar = class_getInstanceVariable(type, "synthesizedRole");
    Ivar identifier = class_getInstanceVariable(type, "axid");
    Method dealloc = class_getInstanceMethod(type, sel_registerName("dealloc"));
    Method remove = class_getClassMethod(type, sel_registerName("removeElementsFromCache:"));
    if (!roleIvar || !identifier || !dealloc || !remove || originalDealloc) return;
    // Guard against changes to private Qt layout rather than assuming offsets.
    if (std::strcmp(ivar_getTypeEncoding(identifier), @encode(QAccessible::Id)) != 0) return;
    idOffset = ivar_getOffset(identifier);
    originalDealloc = reinterpret_cast<Dealloc>(method_getImplementation(dealloc));
    originalRemoveElements = reinterpret_cast<RemoveElements>(method_getImplementation(remove));
    method_setImplementation(dealloc, reinterpret_cast<IMP>(guardedDealloc));
    method_setImplementation(remove, reinterpret_cast<IMP>(guardedRemoveElements));
}
} // namespace cnubs
