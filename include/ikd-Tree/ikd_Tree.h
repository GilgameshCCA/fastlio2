#pragma once
#include <array>
#include <atomic>
#include <cstddef>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <new>
#include <shared_mutex>
#include <queue>
#include <stdexcept>
#include <pthread.h>
#include <chrono>
#include <time.h>
#include <unistd.h>
#include <math.h>
#include <algorithm>
#include <memory.h>
#include <pcl/point_types.h>

#define EPSS 1e-6
#define Minimal_Unbalanced_Tree_Size 10
#define Multi_Thread_Rebuild_Point_Num 1500
#define DOWNSAMPLE_SWITCH true
#define ForceRebuildPercentage 0.2

using namespace std;

// typedef pcl::PointXYZINormal PointType;
// typedef vector<PointType, Eigen::aligned_allocator<PointType>>  PointVector;

struct BoxPointType
{
    float vertex_min[3];
    float vertex_max[3];
};

enum operation_set
{
    ADD_POINT,
    DELETE_POINT,
    DELETE_BOX,
    ADD_BOX,
    DOWNSAMPLE_DELETE,
    PUSH_DOWN
};

enum delete_point_storage_set
{
    NOT_RECORD,
    DELETE_POINTS_REC,
    MULTI_THREAD_REC
};

/**
 * Incremental spatial index with one owned rebuild worker and fixed scratch.
 *
 * Callers use Build/mutation methods for published state and value-returning
 * searches/statistics for observation. Example: Build(points), then pass a
 * caller-owned NearestNeighborResult to Nearest_Search(). Published-tree
 * locking, physical-node limits, ownership counters, and rebuild replay are
 * internal; LocalMap must not mutate nodes, rebuild pointers, queues, or
 * retained storage across this boundary.
 *
 * Public calls acquire their own tree/rebuild locks and copy results into
 * caller-owned values; borrowed input references need remain valid only for
 * the call. Private graph helpers run only under the owning public call's
 * exclusive tree lock or the rebuild worker's selection/tree locks. Foreground
 * capacity failures throw before mutation when preflight can prove them;
 * failures discovered after mutation latch capacity_faulted(), and worker
 * failures are caught and converted to the same fail-stop latch.
 */
template <typename PointType>
class KD_TREE
{
    // using MANUAL_Q_ = MANUAL_Q<typename PointType>;
    // using PointVector = std::vector<PointType>;

    // using MANUAL_Q_ = MANUAL_Q<typename PointType>;
public:
    using PointVector = std::vector<PointType, Eigen::aligned_allocator<PointType>>;
    using Ptr = std::shared_ptr<KD_TREE<PointType>>;
    static constexpr std::size_t kRebuildLogOperationCapacity = 262144U;
    static constexpr std::size_t kNearestNeighborCapacity = 5U;

    struct KD_TREE_NODE
    {
        PointType point;
        int division_axis;
        int TreeSize = 1;
        int invalid_point_num = 0;
        int down_del_num = 0;
        bool point_deleted = false;
        bool tree_deleted = false;
        bool point_downsample_deleted = false;
        bool tree_downsample_deleted = false;
        bool need_push_down_to_left = false;
        bool need_push_down_to_right = false;
        pthread_mutex_t push_down_mutex_lock;
        float node_range_x[2], node_range_y[2], node_range_z[2];
        float radius_sq;
        KD_TREE_NODE *left_son_ptr = nullptr;
        KD_TREE_NODE *right_son_ptr = nullptr;
        KD_TREE_NODE *father_ptr = nullptr;
        // For paper data record
        float alpha_del;
        float alpha_bal;
    };

    struct Operation_Logger_Type
    {
        PointType point;
        BoxPointType boxpoint;
        bool tree_deleted, tree_downsample_deleted;
        operation_set op;
    };
    static constexpr std::size_t kRebuildLogStorageBytes =
        kRebuildLogOperationCapacity * sizeof(Operation_Logger_Type);
    // static const PointType zeroP;

    struct PointType_CMP
    {
        PointType point;
        float dist = 0.0;
        PointType_CMP(PointType p = PointType(), float d = INFINITY)
        {
            this->point = p;
            this->dist = d;
        };
        bool operator<(const PointType_CMP &a) const
        {
            if (fabs(dist - a.dist) < 1e-10)
                return point.x < a.point.x;
            else
                return dist < a.dist;
        }
    };

    // Caller-owned fixed values returned by the only supported five-neighbor query.
    struct NearestNeighborResult
    {
        std::array<PointType, kNearestNeighborCapacity> points{};
        std::array<float, kNearestNeighborCapacity> squared_distances{};
        std::size_t size = 0;
    };

    // Fixed max-heap used only during one stack-owned nearest query.
    template <std::size_t Capacity>
    class MANUAL_HEAP
    {
    public:
        static_assert(Capacity > 0, "nearest heap capacity must be positive");

        // Removes the current farthest candidate and preserves heap order.
        void pop()
        {
            if (heap_size == 0)
                return;
            heap[0] = heap[heap_size - 1];
            heap_size--;
            MoveDown(0);
            return;
        }
        // Copies the farthest candidate; callers must first prove size() > 0.
        PointType_CMP top() const
        {
            return heap[0];
        }
        // Adds one candidate unless the fixed heap is already full.
        void push(const PointType_CMP &point)
        {
            if (heap_size >= static_cast<int>(Capacity))
                return;
            heap[heap_size] = point;
            FloatUp(heap_size);
            heap_size++;
            return;
        }
        // Returns the logical candidate count.
        int size() const
        {
            return heap_size;
        }
        // Resets the logical count without releasing caller-owned storage.
        void clear()
        {
            heap_size = 0;
            return;
        }

    private:
        std::array<PointType_CMP, Capacity> heap{};
        // Restores max-heap order after removing the root.
        void MoveDown(int heap_index)
        {
            int l = heap_index * 2 + 1;
            PointType_CMP tmp = heap[heap_index];
            while (l < heap_size)
            {
                if (l + 1 < heap_size && heap[l] < heap[l + 1])
                    l++;
                if (tmp < heap[l])
                {
                    heap[heap_index] = heap[l];
                    heap_index = l;
                    l = heap_index * 2 + 1;
                }
                else
                    break;
            }
            heap[heap_index] = tmp;
            return;
        }
        // Restores max-heap order after appending one candidate.
        void FloatUp(int heap_index)
        {
            int ancestor = (heap_index - 1) / 2;
            PointType_CMP tmp = heap[heap_index];
            while (heap_index > 0)
            {
                if (heap[ancestor] < tmp)
                {
                    heap[heap_index] = heap[ancestor];
                    heap_index = ancestor;
                    ancestor = (heap_index - 1) / 2;
                }
                else
                    break;
            }
            heap[heap_index] = tmp;
            return;
        }
        int heap_size = 0;
    };

    /**
     * Fixed FIFO used by the asynchronous rebuild replay path.
     *
     * The caller serializes access with rebuild_logger_mutex_lock. A failed
     * try_push leaves size, order, and every stored operation unchanged.
     */
    template <std::size_t Capacity = kRebuildLogOperationCapacity>
    class MANUAL_Q
    {
    private:
        std::size_t head = 0;
        std::size_t tail = 0;
        std::size_t counter = 0;
        std::size_t high_watermark_value = 0;
        using StorageAllocator = std::allocator<Operation_Logger_Type>;
        using StorageTraits = std::allocator_traits<StorageAllocator>;
        StorageAllocator allocator;
        Operation_Logger_Type *q = nullptr;

    public:
        static_assert(Capacity > 0, "rebuild log capacity must be positive");

        // Reserves every fixed slot once without touching unoccupied values.
        MANUAL_Q()
            : q(StorageTraits::allocate(allocator, Capacity))
        {
        }

        // Destroys occupied values before releasing the one fixed allocation.
        ~MANUAL_Q()
        {
            clear();
            StorageTraits::deallocate(allocator, q, Capacity);
        }

        // Fixed storage ownership cannot be copied.
        MANUAL_Q(const MANUAL_Q &) = delete;

        // Fixed storage ownership cannot be copy-assigned.
        MANUAL_Q &operator=(const MANUAL_Q &) = delete;

        // Removes the oldest operation and does nothing when empty.
        void pop()
        {
            if (counter == 0)
                return;
            StorageTraits::destroy(allocator, q + head);
            head = (head + 1) % Capacity;
            counter--;
        }

        // Copies the oldest operation; callers must first prove !empty().
        Operation_Logger_Type front()
        {
            return q[head];
        }

        // Restores the empty state while retaining the lifetime high watermark.
        void clear()
        {
            while (counter > 0)
            {
                StorageTraits::destroy(allocator, q + head);
                head = (head + 1) % Capacity;
                counter--;
            }
            head = 0;
            tail = 0;
        }

        // Appends without overwrite, returning false with no mutation if full.
        bool try_push(const Operation_Logger_Type &op)
        {
            if (counter == Capacity)
                return false;
            StorageTraits::construct(allocator, q + tail, op);
            counter++;
            tail = (tail + 1) % Capacity;
            high_watermark_value = max(high_watermark_value, counter);
            return true;
        }

        // Returns whether no replay operation is stored.
        bool empty() const
        {
            return counter == 0;
        }

        // Returns the current stored operation count.
        std::size_t size() const
        {
            return counter;
        }

        // Returns the compile-time operation limit.
        constexpr std::size_t capacity() const
        {
            return Capacity;
        }

        // Returns the largest size observed since construction.
        std::size_t high_watermark() const
        {
            return high_watermark_value;
        }

        // Checks a whole logical transaction without changing queue state.
        bool can_accept(const std::size_t operation_count) const
        {
            return operation_count <= Capacity - counter;
        }
    };

    // Immutable rebuild-log values copied under the logger mutex.
    struct RebuildLogStatistics
    {
        std::size_t operations = 0;
        std::size_t high_watermark = 0;
        std::size_t limit = kRebuildLogOperationCapacity;
        bool capacity_faulted = false;
    };

    // Copied physical-node ownership counts; the synthetic root is excluded.
    struct NodeStatistics
    {
        std::size_t published_tree_size = 0;
        std::size_t valid_published_points = 0;
        std::size_t published = 0;
        std::size_t rebuild_candidate = 0;
        std::size_t detached_old_pending_delete = 0;
        std::size_t live = 0;
        std::size_t live_high_water = 0;
        std::size_t live_limit = 0;
        std::size_t deleted_point_cache = 0;
        std::size_t deleted_point_cache_high_water = 0;
        std::size_t deleted_point_cache_limit = 0;
        std::size_t synchronous_rebuild_storage_points = 0;
        std::size_t synchronous_rebuild_storage_capacity = 0;
        std::size_t asynchronous_rebuild_storage_points = 0;
        std::size_t asynchronous_rebuild_storage_capacity = 0;
        std::size_t downsample_search_points = 0;
        std::size_t downsample_search_capacity = 0;
        bool capacity_faulted = false;
    };

private:
    enum class NodeOwnership
    {
        Published,
        RebuildCandidate,
        DetachedOld
    };

    // Multi-thread Tree Rebuild
    std::atomic<bool> termination_flag{false};
    bool rebuild_flag = false;
    pthread_t rebuild_thread;
    bool rebuild_thread_started = false;
    pthread_mutex_t working_flag_mutex;
    pthread_mutex_t rebuild_logger_mutex_lock, points_deleted_rebuild_mutex_lock;
    // Serializes rebuild selection through candidate construction and retirement.
    std::mutex rebuild_selection_mutex;
    // Sleeps the worker until a rebuild selection or shutdown is published.
    std::condition_variable rebuild_condition;
    bool rebuild_pending = false;
    // Protects every access to the published node graph and rebuild pointer.
    mutable std::shared_mutex tree_state_mutex;
    // queue<Operation_Logger_Type> Rebuild_Logger;
    MANUAL_Q<> Rebuild_Logger;
    std::atomic<bool> rebuild_log_capacity_fault{false};
    const std::size_t maximum_published_nodes;
    const std::size_t maximum_live_nodes;
    // Keeps multi-counter ownership updates and copied statistics coherent.
    mutable std::mutex node_statistics_mutex;
    std::atomic<std::size_t> published_node_count{0};
    std::atomic<std::size_t> rebuild_candidate_node_count{0};
    std::atomic<std::size_t> detached_old_node_count{0};
    std::atomic<std::size_t> live_node_count{0};
    std::atomic<std::size_t> live_node_high_water{0};
    std::atomic<std::size_t> deleted_point_cache_count{0};
    std::atomic<std::size_t> deleted_point_cache_high_water{0};
    std::atomic<bool> node_capacity_fault{false};
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
    mutable std::mutex rebuild_test_mutex;
    bool pause_rebuild_after_snapshot_for_testing = false;
    bool rebuild_snapshot_ready_for_testing_flag = false;
    bool fail_next_rebuild_after_snapshot_for_testing_flag = false;
    std::atomic<bool> fail_next_published_node_allocation_for_testing_flag{false};
#endif
    PointVector Rebuild_PCL_Storage;
    KD_TREE_NODE **Rebuild_Ptr = nullptr;
    static void *multi_thread_ptr(void *arg);
    void multi_thread_rebuild();
    void start_thread();
    void stop_thread();
    void run_operation(KD_TREE_NODE **root, Operation_Logger_Type operation);
    // Replays FIFO operations onto a detached candidate, optionally yielding.
    void replay_rebuild_operations(KD_TREE_NODE **root, bool yield_to_foreground);
    // Appends while the logger mutex is held and latches overflow without throw.
    void record_rebuild_operation_locked(const Operation_Logger_Type &operation);
    // KD Tree Functions and augmented variables
    float delete_criterion_param = 0.5f;
    float balance_criterion_param = 0.7f;
    float downsample_size = 0.2f;
    bool Delete_Storage_Disabled = false;
    KD_TREE_NODE *STATIC_ROOT_NODE = nullptr;
    PointVector Points_deleted;
    PointVector Downsample_Storage;
    PointVector Multithread_Points_deleted;
    void InitTreeNode(KD_TREE_NODE *root);
    void Test_Lock_States(KD_TREE_NODE *root);
    // Recursively builds one owned tree and frees its partial graph on failure.
    void BuildTree(KD_TREE_NODE **root, int l, int r, PointVector &Storage, NodeOwnership ownership);
    void Rebuild(KD_TREE_NODE **root);
    // Cancels a now-small selection only before the worker takes ownership.
    void cancel_rebuild_if_small_locked(KD_TREE_NODE **root);
    int Delete_by_range(KD_TREE_NODE **root, BoxPointType boxpoint, bool allow_rebuild, bool is_downsample);
    void Delete_by_point(KD_TREE_NODE **root, PointType point, bool allow_rebuild);
    void Add_by_point(KD_TREE_NODE **root, PointType point, bool allow_rebuild, int father_axis, NodeOwnership ownership);
    void Add_by_range(KD_TREE_NODE **root, BoxPointType boxpoint, bool allow_rebuild);
    // Recursively appends candidates without mutating deferred tree flags.
    void Search(
        KD_TREE_NODE *root,
        int k_nearest,
        PointType point,
        MANUAL_HEAP<2 * kNearestNeighborCapacity> &q,
        float max_dist,
        bool apply_parent_flags,
        bool parent_tree_deleted,
        bool parent_tree_downsample_deleted);
    void Search_by_range(KD_TREE_NODE *root, BoxPointType boxpoint, PointVector &Storage);
    void Search_by_radius(KD_TREE_NODE *root, PointType point, float radius, PointVector &Storage);
    bool Criterion_Check(KD_TREE_NODE *root);
    void Push_Down(KD_TREE_NODE *root);
    void Update(KD_TREE_NODE *root);
    void delete_tree_nodes(KD_TREE_NODE **root, NodeOwnership ownership);
    // Allocates and accounts one non-sentinel physical node within hard limits.
    KD_TREE_NODE *create_tree_node(NodeOwnership ownership);
    // Releases and unaccounts one non-sentinel physical node.
    void destroy_tree_node(KD_TREE_NODE *node, NodeOwnership ownership);
    // Transfers a rebuilt subtree without changing the simultaneous live total.
    void publish_rebuild_node_counts(std::size_t old_count, std::size_t new_count);
    // Raises the monotonic simultaneous-node high-water mark.
    void update_live_node_high_water(std::size_t live_count);
    // Raises the lifetime combined deleted-cache high-water mark.
    void update_deleted_point_cache_high_water(std::size_t cache_count);
    // Appends one removed point without exceeding the map-owned cache limit.
    void record_deleted_point(PointVector &storage, const PointType &point);
    // Grows internal point scratch without overshooting the node-count limit.
    void append_bounded_point(PointVector &storage, const PointType &point);
    // Releases the synthetic parent node without traversing its owned tree.
    void release_static_root_node();
    void downsample(KD_TREE_NODE **root);
    bool same_point(PointType a, PointType b);
    float calc_dist(PointType a, PointType b);
    float calc_box_dist(KD_TREE_NODE *node, PointType point);
    static bool point_cmp_x(PointType a, PointType b);
    static bool point_cmp_y(PointType a, PointType b);
    static bool point_cmp_z(PointType a, PointType b);

public:
    KD_TREE(float delete_param = 0.5, float balance_param = 0.6, float box_length = 0.2, std::size_t maximum_published_node_count = 500000U);
    ~KD_TREE();
    void Set_delete_criterion_param(float delete_param)
    {
        delete_criterion_param = delete_param;
    }
    void Set_balance_criterion_param(float balance_param)
    {
        balance_criterion_param = balance_param;
    }
    void set_downsample_param(float downsample_param)
    {
        downsample_size = downsample_param;
    }
    void InitializeKDTree(float delete_param = 0.5, float balance_param = 0.7, float box_length = 0.2);
    int size();
    int validnum();
    void root_alpha(float &alpha_bal, float &alpha_del);
    void Build(PointVector point_cloud);
    /**
     * Returns up to five nearest values in ascending squared-distance order.
     *
     * Tree/rebuild synchronization is internal. The point and maximum distance
     * are inputs; result's logical prefix is replaced without allocation or
     * retained caller addresses. Fewer matches are reported through size.
     */
    void Nearest_Search(PointType point, NearestNeighborResult &result, float max_dist = INFINITY);
    void Box_Search(const BoxPointType &Box_of_Point, PointVector &Storage);
    void Radius_Search(PointType point, const float radius, PointVector &Storage);
    int Add_Points(PointVector &PointToAdd, bool downsample_on);
    void Add_Point_Boxes(vector<BoxPointType> &BoxPoints);
    void Delete_Points(PointVector &PointToDel);
    int Delete_Point_Boxes(vector<BoxPointType> &BoxPoints);
    void flatten(KD_TREE_NODE *root, PointVector &Storage, delete_point_storage_set storage_type);
    // Copies every valid published point without exposing node or scratch storage.
    void copy_valid_points(PointVector &points);
    // Discards collected deleted values atomically and returns their count.
    std::size_t release_removed_points();
    // Checks whether one serialized transaction can log its worst-case writes.
    bool can_reserve_rebuild_log_operations(std::size_t operation_count);
    // Checks a worst-case published-node transaction without reserving state.
    bool can_reserve_published_nodes(std::size_t node_count) const;
    // Reads the two fail-stop latches without sampling counters or locks.
    bool capacity_faulted() const noexcept;
    // Copies true physical-node ownership counters without exposing nodes.
    NodeStatistics node_statistics() const;
    // Copies current, high-water, limit, and latched-fault rebuild-log values.
    RebuildLogStatistics rebuild_log_statistics();
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
    // Fills exact replay slots without a rebuild, only for capacity preflight tests.
    bool fill_rebuild_log_for_testing(std::size_t operation_count);
    // Arms one deterministic pause after the next published-tree snapshot.
    void pause_next_rebuild_after_snapshot_for_testing();
    // Selects the current root for asynchronous rebuild under normal locks.
    bool request_root_rebuild_for_testing();
    // Reports whether the armed rebuild has completed its stable snapshot.
    bool rebuild_snapshot_ready_for_testing() const;
    // Releases an armed snapshot pause so candidate construction can continue.
    void resume_rebuild_after_snapshot_for_testing();
    // Injects one allocation-style worker failure after a stable snapshot.
    void fail_next_rebuild_after_snapshot_for_testing();
    // Injects one foreground node-allocation failure inside a tree transaction.
    void fail_next_published_node_allocation_for_testing();
    // Fills and overflows the real logger to latch its production fault bit.
    void fault_rebuild_log_for_testing();
    // Reports whether a selected rebuild remains active or pending publication.
    bool rebuild_active_for_testing() const;
#endif
    BoxPointType tree_range();
    PointVector PCL_Storage;
    KD_TREE_NODE *Root_Node = nullptr;
};

// template <typename PointType>
// PointType KD_TREE<PointType>::zeroP = PointType(0,0,0);
