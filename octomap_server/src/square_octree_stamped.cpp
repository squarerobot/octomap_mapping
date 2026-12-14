// Copyright 2020-2026, Square Robot, Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Square Robot, Inc. nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include "octomap_server/square_octree_stamped.hpp"

#include <deque>

namespace octomap
{
uint32_t SquareOcTreeNodeStamped::time = 0;

SquareOcTreeStamped::SquareOcTreeStamped(double in_resolution)
: OccupancyOcTreeBase<SquareOcTreeNodeStamped>(in_resolution)
{
  SquareOcTreeStampedMemberInit.ensureLinking();
}

uint32_t SquareOcTreeStamped::getLastUpdateTime()
{
  return time_last_updated;
}

void SquareOcTreeStamped::updateTime(uint32_t t)
{
  time_last_updated = t;
  if (this->root) {
    root->setTime(t);
  }
}

void SquareOcTreeStamped::degradeOutdatedNodes(uint32_t time_thres, uint32_t current_time)
{
  for (leaf_iterator it = this->begin_leafs(), end = this->end_leafs(); it != end; ++it) {
    if (this->isNodeOccupied(*it) && ((current_time - it->getTimestamp()) > time_thres)) {
      OccupancyOcTreeBase<SquareOcTreeNodeStamped>::updateNodeLogOdds(&*it, prob_miss_log);
    }
  }
}

void SquareOcTreeStamped::removeNodesByTime(uint32_t epoch, bool before)
{
  std::deque<OcTreeKey> keys_to_remove;
  bool remove_all = true;
  for (leaf_iterator it = this->begin_leafs(); it != this->end_leafs(); ++it) {
    if (it->getTimestamp() < epoch && before == true) {
      keys_to_remove.push_back(it.getKey());
    } else if (it->getTimestamp() > epoch && before == false) {
      keys_to_remove.push_back(it.getKey());
    } else {
      remove_all = false;
    }
  }
  // If we remove all the leafs, reset the tree to avoid undefined behavior
  if (remove_all) {
    this->clear();
  } else {
    // Not deleteNode(k): it leaks the child array of every inner node it empties.
    for (auto k : keys_to_remove) {
      if (this->root != NULL) {
        deleteLeafRecurs(this->root, 0, k);
      }
    }
  }
}

bool SquareOcTreeStamped::deleteLeafRecurs(
  SquareOcTreeNodeStamped * node, unsigned int depth, const OcTreeKey & key)
{
  if (depth >= this->tree_depth) {  // on the last level: the parent deletes this leaf
    return true;
  }

  unsigned int pos = computeChildIdx(key, this->tree_depth - 1 - depth);
  if (!this->nodeChildExists(node, pos)) {
    if (!this->nodeHasChildren(node) && node != this->root) {
      // A pruned node covers the key: expand it so the leaf can be deleted.
      this->expandNode(node);
    } else {
      return false;
    }
  }

  SquareOcTreeNodeStamped * child = this->getNodeChild(node, pos);
  if (deleteLeafRecurs(child, depth + 1, key)) {
    child->releaseEmptyChildArray();
    this->deleteNodeChild(node, pos);
    if (!this->nodeHasChildren(node)) {
      return true;
    }
    node->updateOccupancyChildren();
  }
  return false;
}

void SquareOcTreeStamped::updateNodeLogOdds(
  SquareOcTreeNodeStamped * node, const float & update) const
{
  OccupancyOcTreeBase<SquareOcTreeNodeStamped>::updateNodeLogOdds(node, update);
  node->updateTimestamp();
}

SquareOcTreeStamped::StaticMemberInitializer SquareOcTreeStamped::SquareOcTreeStampedMemberInit;
}  // namespace octomap
