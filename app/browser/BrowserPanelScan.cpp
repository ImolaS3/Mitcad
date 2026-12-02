// SPDX-License-Identifier: MIT
// The scan tools' BrowserPanel member (FORK.md): the rows of the point
// clouds a window selection in the view takes. Kept apart from
// BrowserPanel.cpp so that MitCad's own file does not change.
#include "BrowserPanel.hpp"

#include <QItemSelectionModel>
#include <QSignalBlocker>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>

namespace mitcad {

void BrowserPanel::selectPointClouds(const QStringList& names) {
  if (names.isEmpty()) {
    return;
  }
  const QSignalBlocker blocker(m_tree);
  QTreeWidgetItem* first = nullptr;
  for (QTreeWidgetItemIterator it(m_tree); *it != nullptr; ++it) {
    const BrowserNode node = nodeOf(*it);
    if (node.type == BrowserNode::Type::PointCloud && names.contains(node.uid)) {
      (*it)->setSelected(true);
      if (first == nullptr) {
        first = *it;
      }
    }
  }
  if (first != nullptr) {
    m_tree->scrollToItem(first);
    m_tree->setCurrentItem(first, 0, QItemSelectionModel::NoUpdate);
    m_tree->setFocus(Qt::OtherFocusReason);
  }
}

} // namespace mitcad
