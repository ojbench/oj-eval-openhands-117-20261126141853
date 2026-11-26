#ifndef SRC_HPP
#define SRC_HPP

#include <cstddef>
#include <cstdint>
#include <vector>

/**
 * 枚举类，用于枚举可能的置换策略
 */
enum class ReplacementPolicy { kDEFAULT = 0, kFIFO, kLRU, kMRU, kLRU_K };

static constexpr std::size_t INVALID_TIME = static_cast<std::size_t>(-1);

/**
 * @brief 链表节点，用于维护缓存中的页
 */
struct ListNode {
  std::size_t page_id;
  ListNode* prev;
  ListNode* next;
};

/**
 * @brief 访问历史记录
 */
struct AccessRecord {
  std::size_t time;
};

/**
 * @brief 该类用于维护每一个页对应的信息以及其访问历史，用于在尝试置换时查询需要的信息。
 */
class PageNode {
public:
  std::size_t page_id_;
  std::size_t insert_time_;       // 插入时间（用于 FIFO）
  std::size_t last_access_time_;  // 最后一次访问时间（用于 LRU/MRU）
  std::size_t first_access_time_; // 第一次访问时间（用于 LRU-K 平局处理）
  std::size_t access_count_;      // 访问次数
  std::vector<AccessRecord> access_history_; // 访问历史（按时间顺序）
  ListNode* list_node_;           // 指向双向链表中的节点

  PageNode()
      : page_id_(0), insert_time_(0), last_access_time_(0),
        first_access_time_(0), access_count_(0), list_node_(nullptr) {}

  explicit PageNode(std::size_t pid, std::size_t t)
      : page_id_(pid), insert_time_(t), last_access_time_(t),
        first_access_time_(t), access_count_(1), list_node_(nullptr) {
    access_history_.push_back({t});
  }
};

class ReplacementManager {
public:
  constexpr static std::size_t npos = -1;

  ReplacementManager() = delete;

  /**
   * @brief 初始化整个类
   */
  ReplacementManager(std::size_t max_size, std::size_t k, ReplacementPolicy default_policy)
      : max_size_(max_size), k_(k), default_policy_(default_policy),
        current_time_(0), size_(0) {
    // 初始化头尾哨兵节点
    head_ = new ListNode();
    tail_ = new ListNode();
    head_->next = tail_;
    tail_->prev = head_;

    // We need a hash table to map page_id -> PageNode*.
    // Since we can't use STL containers, we'll use a simple open-addressing hash table.
    hash_table_ = new PageNode*[hash_table_capacity_];
    for (int i = 0; i < hash_table_capacity_; ++i) {
      hash_table_[i] = nullptr;
    }
  }

  /**
   * @brief 析构函数
   */
  ~ReplacementManager() {
    // 释放所有页节点
    for (int i = 0; i < hash_table_capacity_; ++i) {
      if (hash_table_[i] != nullptr) {
        delete hash_table_[i];
      }
    }
    delete[] hash_table_;
    // 释放链表节点
    ListNode* cur = head_;
    while (cur != nullptr) {
      ListNode* next = cur->next;
      delete cur;
      cur = next;
    }
  }

  /**
   * @brief 重设当前默认的缓存置换政策
   */
  void SwitchDefaultPolicy(ReplacementPolicy default_policy) {
    default_policy_ = default_policy;
  }

  /**
   * @brief 访问某个页面。
   */
  void Visit(std::size_t page_id, std::size_t& evict_id, ReplacementPolicy policy = ReplacementPolicy::kDEFAULT) {
    evict_id = npos;

    // Resolve default policy
    if (policy == ReplacementPolicy::kDEFAULT) {
      policy = default_policy_;
    }

    // Check if page is already in cache using hash table
    int idx = hash(page_id);
    PageNode* node = nullptr;
    int attempts = 0;
    while (attempts < hash_table_capacity_) {
      if (hash_table_[(idx + attempts) % hash_table_capacity_] == nullptr) {
        break;
      }
      if (hash_table_[(idx + attempts) % hash_table_capacity_]->page_id_ == page_id) {
        node = hash_table_[(idx + attempts) % hash_table_capacity_];
        break;
      }
      attempts++;
    }

    if (node != nullptr) {
      // Page already in cache - just record access
      record_access(node, current_time_);
    } else {
      // Page not in cache
      if (size_ >= max_size_) {
        // Cache full - need to evict
        std::size_t evict_page = find_evict(policy);
        if (evict_page != npos) {
          evict_id = evict_page;
          remove_page(evict_page);
        }
      }
      // Add new page
      add_page(page_id, current_time_);
    }
    current_time_++;
  }

  /**
   * @brief 强制地删除特定的页
   */
  bool RemovePage(std::size_t page_id) {
    int idx = hash(page_id);
    int attempts = 0;
    while (attempts < hash_table_capacity_) {
      PageNode* node = hash_table_[(idx + attempts) % hash_table_capacity_];
      if (node == nullptr) {
        return false;
      }
      if (node->page_id_ == page_id) {
        remove_page_from_cache(node);
        return true;
      }
      attempts++;
    }
    return false;
  }

  /**
   * @brief 查询特定策略下首先被置换的页
   */
  [[nodiscard]] std::size_t TryEvict(ReplacementPolicy policy = ReplacementPolicy::kDEFAULT) const {
    if (policy == ReplacementPolicy::kDEFAULT) {
      policy = default_policy_;
    }
    if (size_ < max_size_) {
      return npos;
    }
    return find_evict_const(policy);
  }

  /**
   * @brief 返回当前缓存管理器是否为空。
   */
  [[nodiscard]] bool Empty() const {
    return size_ == 0;
  }

  /**
   * @brief 返回当前缓存管理器是否已满
   */
  [[nodiscard]] bool Full() const {
    return size_ >= max_size_;
  }

  /**
   * @brief 返回当前缓存管理器中页的数量
   */
  [[nodiscard]] std::size_t Size() const {
    return size_;
  }

private:
  std::size_t max_size_;
  std::size_t k_;
  ReplacementPolicy default_policy_;
  std::size_t current_time_;
  std::size_t size_;
  ListNode* head_;
  ListNode* tail_;
  PageNode** hash_table_;
  static constexpr int hash_table_capacity_ = 1 << 16; // 65536

  // Hash function
  static int hash(std::size_t key) {
    return static_cast<int>(key % hash_table_capacity_);
  }

  // Record an access for a page
  void record_access(PageNode* node, std::size_t time) {
    node->last_access_time_ = time;
    node->access_count_++;
    node->access_history_.push_back({time});
  }

  // Add a new page to the cache
  void add_page(std::size_t page_id, std::size_t time) {
    PageNode* node = new PageNode(page_id, time);
    // Insert at front of doubly linked list (after head)
    ListNode* list_node = new ListNode();
    list_node->page_id = page_id;
    list_node->prev = head_;
    list_node->next = head_->next;
    head_->next->prev = list_node;
    head_->next = list_node;
    node->list_node_ = list_node;

    // Insert into hash table
    int idx = hash(page_id);
    int attempts = 0;
    while (attempts < hash_table_capacity_) {
      if (hash_table_[(idx + attempts) % hash_table_capacity_] == nullptr) {
        hash_table_[(idx + attempts) % hash_table_capacity_] = node;
        break;
      }
      attempts++;
    }

    size_++;
  }

  // Find the page to evict based on policy
  std::size_t find_evict(ReplacementPolicy policy) {
    switch (policy) {
      case ReplacementPolicy::kFIFO:
        return fifo_evict();
      case ReplacementPolicy::kLRU:
        return lru_evict();
      case ReplacementPolicy::kMRU:
        return mru_evict();
      case ReplacementPolicy::kLRU_K:
        return lru_k_evict();
      default:
        return fifo_evict();
    }
  }

  // Find the page to evict based on policy (const version for TryEvict)
  std::size_t find_evict_const(ReplacementPolicy policy) const {
    switch (policy) {
      case ReplacementPolicy::kFIFO:
        return fifo_evict_const();
      case ReplacementPolicy::kLRU:
        return lru_evict_const();
      case ReplacementPolicy::kMRU:
        return mru_evict_const();
      case ReplacementPolicy::kLRU_K:
        return lru_k_evict_const();
      default:
        return fifo_evict_const();
    }
  }

  // FIFO: evict the page that was inserted earliest
  std::size_t fifo_evict() {
    ListNode* oldest = tail_->prev;
    std::size_t page_id = oldest->page_id;
    remove_page(page_id);
    return page_id;
  }

  // LRU: evict the page whose last access is earliest
  std::size_t lru_evict() {
    std::size_t min_time = INVALID_TIME;
    std::size_t evict_id = npos;
    ListNode* cur = head_->next;
    while (cur != tail_) {
      int idx = hash(cur->page_id);
      int attempts = 0;
      PageNode* node = nullptr;
      while (attempts < hash_table_capacity_) {
        PageNode* candidate = hash_table_[(idx + attempts) % hash_table_capacity_];
        if (candidate == nullptr) break;
        if (candidate->page_id_ == cur->page_id) {
          node = candidate;
          break;
        }
        attempts++;
      }
      if (node != nullptr && node->last_access_time_ < min_time) {
        min_time = node->last_access_time_;
        evict_id = node->page_id_;
      }
      cur = cur->next;
    }
    if (evict_id != npos) {
      remove_page(evict_id);
    }
    return evict_id;
  }

  // MRU: evict the page whose last access is latest
  std::size_t mru_evict() {
    bool found = false;
    std::size_t max_time = 0;
    std::size_t evict_id = npos;
    ListNode* cur = head_->next;
    while (cur != tail_) {
      int idx = hash(cur->page_id);
      int attempts = 0;
      PageNode* node = nullptr;
      while (attempts < hash_table_capacity_) {
        PageNode* candidate = hash_table_[(idx + attempts) % hash_table_capacity_];
        if (candidate == nullptr) break;
        if (candidate->page_id_ == cur->page_id) {
          node = candidate;
          break;
        }
        attempts++;
      }
      if (node != nullptr && (!found || node->last_access_time_ > max_time)) {
        max_time = node->last_access_time_;
        evict_id = node->page_id_;
        found = true;
      }
      cur = cur->next;
    }
    if (evict_id != npos) {
      remove_page(evict_id);
    }
    return evict_id;
  }

  // LRU-K: evict the page whose k-th-from-beginning access is earliest
  // If < k accesses, treat as -∞, tie-break by earliest first access
  std::size_t lru_k_evict() {
    std::size_t best_time = INVALID_TIME;
    std::size_t best_first_time = INVALID_TIME; // For -∞ pages, pick earliest first access
    std::size_t evict_id = npos;
    bool has_inf = false;

    ListNode* cur = head_->next;
    while (cur != tail_) {
      int idx = hash(cur->page_id);
      int attempts = 0;
      PageNode* node = nullptr;
      while (attempts < hash_table_capacity_) {
        PageNode* candidate = hash_table_[(idx + attempts) % hash_table_capacity_];
        if (candidate == nullptr) break;
        if (candidate->page_id_ == cur->page_id) {
          node = candidate;
          break;
        }
        attempts++;
      }
      if (node == nullptr) continue;

      if (node->access_count_ < k_) {
        // -∞ case
        if (!has_inf) {
          best_time = INVALID_TIME;
          best_first_time = node->first_access_time_;
          evict_id = node->page_id_;
          has_inf = true;
        } else {
          // Tie-break: earliest first access
          if (node->first_access_time_ < best_first_time) {
            best_first_time = node->first_access_time_;
            evict_id = node->page_id_;
          }
        }
      } else {
        // Has k accesses, get k-th from beginning
        std::size_t kth_time = node->access_history_[k_ - 1].time;
        if (!has_inf) {
          if (kth_time < best_time) {
            best_time = kth_time;
            evict_id = node->page_id_;
          }
        }
        // If we already have a -∞ candidate, non-∞ never replaces it
      }
      cur = cur->next;
    }
    if (evict_id != npos) {
      remove_page(evict_id);
    }
    return evict_id;
  }

  // Const versions for TryEvict
  std::size_t fifo_evict_const() const {
    ListNode* oldest = tail_->prev;
    return oldest->page_id;
  }

  std::size_t lru_evict_const() const {
    std::size_t min_time = INVALID_TIME;
    std::size_t evict_id = npos;
    ListNode* cur = head_->next;
    while (cur != tail_) {
      int idx = hash(cur->page_id);
      int attempts = 0;
      PageNode* node = nullptr;
      while (attempts < hash_table_capacity_) {
        PageNode* candidate = hash_table_[(idx + attempts) % hash_table_capacity_];
        if (candidate == nullptr) break;
        if (candidate->page_id_ == cur->page_id) {
          node = candidate;
          break;
        }
        attempts++;
      }
      if (node != nullptr && node->last_access_time_ < min_time) {
        min_time = node->last_access_time_;
        evict_id = node->page_id_;
      }
      cur = cur->next;
    }
    return evict_id;
  }

  std::size_t mru_evict_const() const {
    bool found = false;
    std::size_t max_time = 0;
    std::size_t evict_id = npos;
    ListNode* cur = head_->next;
    while (cur != tail_) {
      int idx = hash(cur->page_id);
      int attempts = 0;
      PageNode* node = nullptr;
      while (attempts < hash_table_capacity_) {
        PageNode* candidate = hash_table_[(idx + attempts) % hash_table_capacity_];
        if (candidate == nullptr) break;
        if (candidate->page_id_ == cur->page_id) {
          node = candidate;
          break;
        }
        attempts++;
      }
      if (node != nullptr && (!found || node->last_access_time_ > max_time)) {
        max_time = node->last_access_time_;
        evict_id = node->page_id_;
        found = true;
      }
      cur = cur->next;
    }
    return evict_id;
  }

  std::size_t lru_k_evict_const() const {
    std::size_t best_time = INVALID_TIME;
    std::size_t best_first_time = INVALID_TIME;
    std::size_t evict_id = npos;
    bool has_inf = false;

    ListNode* cur = head_->next;
    while (cur != tail_) {
      int idx = hash(cur->page_id);
      int attempts = 0;
      PageNode* node = nullptr;
      while (attempts < hash_table_capacity_) {
        PageNode* candidate = hash_table_[(idx + attempts) % hash_table_capacity_];
        if (candidate == nullptr) break;
        if (candidate->page_id_ == cur->page_id) {
          node = candidate;
          break;
        }
        attempts++;
      }
      if (node == nullptr) continue;

      if (node->access_count_ < k_) {
        if (!has_inf) {
          best_time = INVALID_TIME;
          best_first_time = node->first_access_time_;
          evict_id = node->page_id_;
          has_inf = true;
        } else {
          if (node->first_access_time_ < best_first_time) {
            best_first_time = node->first_access_time_;
            evict_id = node->page_id_;
          }
        }
      } else {
        std::size_t kth_time = node->access_history_[k_ - 1].time;
        if (!has_inf) {
          if (kth_time < best_time) {
            best_time = kth_time;
            evict_id = node->page_id_;
          }
        }
      }
      cur = cur->next;
    }
    return evict_id;
  }

  // Remove a page from the cache (by page_id)
  void remove_page(std::size_t page_id) {
    int idx = hash(page_id);
    int attempts = 0;
    while (attempts < hash_table_capacity_) {
      PageNode* node = hash_table_[(idx + attempts) % hash_table_capacity_];
      if (node == nullptr) return;
      if (node->page_id_ == page_id) {
        remove_page_from_cache(node);
        return;
      }
      attempts++;
    }
  }

  // Remove a page node from the cache data structures
  void remove_page_from_cache(PageNode* node) {
    // Remove from doubly linked list
    if (node->list_node_ != nullptr) {
      ListNode* ln = node->list_node_;
      if (ln->prev != nullptr) ln->prev->next = ln->next;
      if (ln->next != nullptr) ln->next->prev = ln->prev;
      delete ln;
      node->list_node_ = nullptr;
    }

    // Remove from hash table
    int idx = hash(node->page_id_);
    int attempts = 0;
    while (attempts < hash_table_capacity_) {
      int pos = (idx + attempts) % hash_table_capacity_;
      if (hash_table_[pos] == nullptr) break;
      if (hash_table_[pos] == node) {
        hash_table_[pos] = nullptr;
        break;
      }
      attempts++;
    }

    delete node;
    size_--;
  }
};
#endif
