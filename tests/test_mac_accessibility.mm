#include <QApplication>
#include <QTableWidget>
#include <QAccessible>
#include <Foundation/Foundation.h>
#include <iostream>

namespace cnubs { void installMacAccessibilityWorkaround(); }
// Only the native entry points exercised by this regression test.
@interface NSObject (CNUBSAccessibilityTest)
+ (id)elementWithId:(QAccessible::Id)identifier;
- (NSArray*)accessibilitySelectedChildren;
@end

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    cnubs::installMacAccessibilityWorkaround();
    QAccessible::setActive(true);
    QTableWidget table(4, 3);
    table.setSelectionBehavior(QAbstractItemView::SelectRows);
    table.setSelectionMode(QAbstractItemView::SingleSelection);
    for (int row = 0; row < table.rowCount(); ++row)
        for (int col = 0; col < table.columnCount(); ++col)
            table.setItem(row, col, new QTableWidgetItem(QString::number(row*10+col)));
    auto* accessible = QAccessible::queryAccessibleInterface(&table);
    const auto identifier = QAccessible::uniqueId(accessible);
    Class type = NSClassFromString(@"QMacAccessibilityElement");
    if (!type) return 1;
    for (int i = 0; i < 25; ++i) {
        table.selectRow(i%4);
        @autoreleasepool {
            id element = [type elementWithId:identifier];
            if ([[element accessibilitySelectedChildren] count] != 3 ||
                QAccessible::accessibleInterface(identifier) != accessible) {
                std::cerr << "Native table accessibility ownership regression.\n";
                return 1;
            }
        }
        app.processEvents();
    }
    table.setColumnCount(2);
    table.selectRow(0);
    @autoreleasepool {
        id element = [type elementWithId:identifier];
        if ([[element accessibilitySelectedChildren] count] != 2 ||
            QAccessible::accessibleInterface(identifier) != accessible) return 1;
    }
    std::cout << "Native macOS selected-cell scans and table resizing passed.\n";
    return 0;
}
