#include "ikd_Tree.h"

/*
Description: ikd-Tree: an incremental k-d tree for robotic applications
Author: Yixi Cai
email: yixicai@connect.hku.hk
*/

namespace
{
// Releases one successfully acquired pthread mutex on every scope exit.
class PthreadMutexGuard
{
public:
    // Acquires the borrowed initialized mutex or throws on lock failure.
    explicit PthreadMutexGuard(pthread_mutex_t &mutex)
        : mutex_(&mutex)
    {
        const int result = pthread_mutex_lock(mutex_);
        if (result != 0)
            throw std::runtime_error("ikd pthread mutex lock failed");
    }

    // Releases the borrowed mutex after normal or exceptional completion.
    ~PthreadMutexGuard()
    {
        pthread_mutex_unlock(mutex_);
    }

    // A guard cannot duplicate ownership of one acquired mutex.
    PthreadMutexGuard(const PthreadMutexGuard &) = delete;
    // A guard cannot replace its acquired mutex ownership.
    PthreadMutexGuard &operator=(const PthreadMutexGuard &) = delete;

private:
    pthread_mutex_t *mutex_;
};
}

// Constructs one empty tree and starts its owned background rebuild worker.
template <typename PointType>
KD_TREE<PointType>::KD_TREE(
    float delete_param,
    float balance_param,
    float box_length,
    std::size_t maximum_published_node_count)
    : maximum_published_nodes(maximum_published_node_count),
      maximum_live_nodes(maximum_published_node_count * 2U)
{
    delete_criterion_param = delete_param;
    balance_criterion_param = balance_param;
    downsample_size = box_length;
    Rebuild_Logger.clear();
    termination_flag = false;
    start_thread();
}

// Joins the worker before releasing every node, sentinel, queue, and vector.
template <typename PointType>
KD_TREE<PointType>::~KD_TREE()
{
    stop_thread();
    Delete_Storage_Disabled = true;
    delete_tree_nodes(&Root_Node, NodeOwnership::Published);
    release_static_root_node();
}



template <typename PointType>
void KD_TREE<PointType>::InitializeKDTree(float delete_param, float balance_param, float box_length)
{
    Set_delete_criterion_param(delete_param);
    Set_balance_criterion_param(balance_param);
    set_downsample_param(box_length);
}

// Initializes one detached node and its per-node deferred-propagation mutex.
template <typename PointType>
void KD_TREE<PointType>::InitTreeNode(KD_TREE_NODE *root)
{
    root->point.x = 0.0f;
    root->point.y = 0.0f;
    root->point.z = 0.0f;
    root->node_range_x[0] = 0.0f;
    root->node_range_x[1] = 0.0f;
    root->node_range_y[0] = 0.0f;
    root->node_range_y[1] = 0.0f;
    root->node_range_z[0] = 0.0f;
    root->node_range_z[1] = 0.0f;
    root->radius_sq = 0.0f;
    root->division_axis = 0;
    root->father_ptr = nullptr;
    root->left_son_ptr = nullptr;
    root->right_son_ptr = nullptr;
    root->TreeSize = 0;
    root->invalid_point_num = 0;
    root->down_del_num = 0;
    root->point_deleted = false;
    root->tree_deleted = false;
    root->need_push_down_to_left = false;
    root->need_push_down_to_right = false;
    root->point_downsample_deleted = false;
    pthread_mutex_init(&(root->push_down_mutex_lock), NULL);
}

// Advances the monotonic simultaneous-node high-water mark.
template <typename PointType>
void KD_TREE<PointType>::update_live_node_high_water(
    const std::size_t live_count)
{
    std::size_t observed =
        live_node_high_water.load(std::memory_order_relaxed);
    while (observed < live_count &&
           !live_node_high_water.compare_exchange_weak(
               observed,
               live_count,
               std::memory_order_release,
               std::memory_order_relaxed))
    {
    }
}

// Advances the monotonic combined deleted-cache high-water mark.
template <typename PointType>
void KD_TREE<PointType>::update_deleted_point_cache_high_water(
    const std::size_t cache_count)
{
    std::size_t observed =
        deleted_point_cache_high_water.load(std::memory_order_relaxed);
    while (observed < cache_count &&
           !deleted_point_cache_high_water.compare_exchange_weak(
               observed,
               cache_count,
               std::memory_order_release,
               std::memory_order_relaxed))
    {
    }
}

// Reserves both one ownership slot and one simultaneous-live slot before new.
template <typename PointType>
typename KD_TREE<PointType>::KD_TREE_NODE *
KD_TREE<PointType>::create_tree_node(const NodeOwnership ownership)
{
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
    if (ownership == NodeOwnership::Published &&
        fail_next_published_node_allocation_for_testing_flag.exchange(
            false,
            std::memory_order_acq_rel))
    {
        node_capacity_fault.store(true, std::memory_order_release);
        throw std::length_error("injected ikd published-node allocation failure");
    }
#endif
    const std::lock_guard<std::mutex> statistics_lock(
        node_statistics_mutex);
    std::atomic<std::size_t> *owner_count = &published_node_count;
    if (ownership == NodeOwnership::RebuildCandidate)
        owner_count = &rebuild_candidate_node_count;
    else if (ownership == NodeOwnership::DetachedOld)
        owner_count = &detached_old_node_count;

    std::size_t owned = owner_count->load(std::memory_order_acquire);
    while (owned < maximum_published_nodes &&
           !owner_count->compare_exchange_weak(
               owned,
               owned + 1U,
               std::memory_order_acq_rel,
               std::memory_order_acquire))
    {
    }
    if (owned >= maximum_published_nodes)
    {
        node_capacity_fault.store(true, std::memory_order_release);
        throw std::length_error("ikd node owner capacity exhausted");
    }

    std::size_t live = live_node_count.load(std::memory_order_acquire);
    while (live < maximum_live_nodes &&
           !live_node_count.compare_exchange_weak(
               live,
               live + 1U,
               std::memory_order_acq_rel,
               std::memory_order_acquire))
    {
    }
    if (live >= maximum_live_nodes)
    {
        owner_count->fetch_sub(1U, std::memory_order_acq_rel);
        node_capacity_fault.store(true, std::memory_order_release);
        throw std::length_error("ikd simultaneous node capacity exhausted");
    }

    try
    {
        KD_TREE_NODE *node = new KD_TREE_NODE;
        update_live_node_high_water(live + 1U);
        return node;
    }
    catch (...)
    {
        live_node_count.fetch_sub(1U, std::memory_order_acq_rel);
        owner_count->fetch_sub(1U, std::memory_order_acq_rel);
        throw;
    }
}

// Destroys one accounted node and releases both ownership counters.
template <typename PointType>
void KD_TREE<PointType>::destroy_tree_node(
    KD_TREE_NODE *node,
    const NodeOwnership ownership)
{
    const std::lock_guard<std::mutex> statistics_lock(
        node_statistics_mutex);
    delete node;
    if (ownership == NodeOwnership::RebuildCandidate)
        rebuild_candidate_node_count.fetch_sub(1U, std::memory_order_acq_rel);
    else if (ownership == NodeOwnership::DetachedOld)
        detached_old_node_count.fetch_sub(1U, std::memory_order_acq_rel);
    else
        published_node_count.fetch_sub(1U, std::memory_order_acq_rel);
    live_node_count.fetch_sub(1U, std::memory_order_acq_rel);
}

// Reclassifies the two subtrees published by one atomic pointer replacement.
template <typename PointType>
void KD_TREE<PointType>::publish_rebuild_node_counts(
    const std::size_t old_count,
    const std::size_t new_count)
{
    const std::lock_guard<std::mutex> statistics_lock(
        node_statistics_mutex);
    rebuild_candidate_node_count.fetch_sub(
        new_count,
        std::memory_order_acq_rel);
    published_node_count.fetch_sub(old_count, std::memory_order_acq_rel);
    published_node_count.fetch_add(new_count, std::memory_order_acq_rel);
    detached_old_node_count.fetch_add(old_count, std::memory_order_acq_rel);
}

// Reserves one combined deleted-cache slot before appending its copied value.
template <typename PointType>
void KD_TREE<PointType>::record_deleted_point(
    PointVector &storage,
    const PointType &point)
{
    const std::lock_guard<std::mutex> statistics_lock(
        node_statistics_mutex);
    std::size_t count =
        deleted_point_cache_count.load(std::memory_order_acquire);
    while (count < maximum_published_nodes &&
           !deleted_point_cache_count.compare_exchange_weak(
               count,
               count + 1U,
               std::memory_order_acq_rel,
               std::memory_order_acquire))
    {
    }
    if (count >= maximum_published_nodes)
    {
        node_capacity_fault.store(true, std::memory_order_release);
        return;
    }
    try
    {
        storage.push_back(point);
        update_deleted_point_cache_high_water(count + 1U);
    }
    catch (...)
    {
        deleted_point_cache_count.fetch_sub(1U, std::memory_order_acq_rel);
        throw;
    }
}

// Appends one copied point with a final growth step clamped to the hard limit.
template <typename PointType>
void KD_TREE<PointType>::append_bounded_point(
    PointVector &storage,
    const PointType &point)
{
    if (storage.size() >= maximum_published_nodes)
        throw std::length_error("ikd point scratch capacity exhausted");
    if (storage.size() == storage.capacity())
    {
        const std::size_t growth = storage.capacity() == 0U
            ? 1U
            : min(
                  storage.capacity(),
                  maximum_published_nodes - storage.capacity());
        storage.reserve(storage.capacity() + growth);
    }
    storage.push_back(point);
}

// Copies the published physical-node count under the shared tree lock.
template <typename PointType>
int KD_TREE<PointType>::size()
{
    const std::shared_lock<std::shared_mutex> tree_lock(tree_state_mutex);
    return Root_Node == nullptr ? 0 : Root_Node->TreeSize;
}

// Copies the published spatial bounds while replacement is excluded.
template <typename PointType>
BoxPointType KD_TREE<PointType>::tree_range()
{
    const std::shared_lock<std::shared_mutex> tree_lock(tree_state_mutex);
    BoxPointType range{};
    if (Root_Node != nullptr)
    {
        range.vertex_min[0] = Root_Node->node_range_x[0];
        range.vertex_min[1] = Root_Node->node_range_y[0];
        range.vertex_min[2] = Root_Node->node_range_z[0];
        range.vertex_max[0] = Root_Node->node_range_x[1];
        range.vertex_max[1] = Root_Node->node_range_y[1];
        range.vertex_max[2] = Root_Node->node_range_z[1];
    }
    return range;
}

// Copies the current valid-node count, returning zero for an empty tree.
template <typename PointType>
int KD_TREE<PointType>::validnum()
{
    const std::shared_lock<std::shared_mutex> tree_lock(tree_state_mutex);
    return Root_Node == nullptr
        ? 0
        : Root_Node->TreeSize - Root_Node->invalid_point_num;
}

// Copies the root balance/deletion ratios from one stable published graph.
template <typename PointType>
void KD_TREE<PointType>::root_alpha(float &alpha_bal, float &alpha_del)
{
    const std::shared_lock<std::shared_mutex> tree_lock(tree_state_mutex);
    alpha_bal = Root_Node == nullptr ? 0.0f : Root_Node->alpha_bal;
    alpha_del = Root_Node == nullptr ? 0.0f : Root_Node->alpha_del;
}

// Initializes synchronization state and starts the sole rebuild worker.
template <typename PointType>
void KD_TREE<PointType>::start_thread()
{
    pthread_mutex_init(&termination_flag_mutex_lock, NULL);
    pthread_mutex_init(&rebuild_logger_mutex_lock, NULL);
    pthread_mutex_init(&points_deleted_rebuild_mutex_lock, NULL);
    pthread_mutex_init(&working_flag_mutex, NULL);
    const int create_result = pthread_create(
        &rebuild_thread, NULL, multi_thread_ptr, (void *)this);
    if (create_result != 0)
    {
        pthread_mutex_destroy(&termination_flag_mutex_lock);
        pthread_mutex_destroy(&rebuild_logger_mutex_lock);
        pthread_mutex_destroy(&points_deleted_rebuild_mutex_lock);
        pthread_mutex_destroy(&working_flag_mutex);
        throw std::runtime_error("ikd rebuild worker could not start");
    }
    rebuild_thread_started = true;
    printf("Multi thread started \n");
}

// Signals and joins the rebuild worker before destroying shared mutex state.
template <typename PointType>
void KD_TREE<PointType>::stop_thread()
{
    pthread_mutex_lock(&termination_flag_mutex_lock);
    termination_flag = true;
    pthread_mutex_unlock(&termination_flag_mutex_lock);
    if (rebuild_thread_started)
    {
        pthread_join(rebuild_thread, NULL);
        rebuild_thread_started = false;
    }
    pthread_mutex_destroy(&termination_flag_mutex_lock);
    pthread_mutex_destroy(&rebuild_logger_mutex_lock);
    pthread_mutex_destroy(&points_deleted_rebuild_mutex_lock);
    pthread_mutex_destroy(&working_flag_mutex);
}

// Bridges pthread startup and converts any last-resort exception to fail-stop.
template <typename PointType>
void *KD_TREE<PointType>::multi_thread_ptr(void *arg)
{
    KD_TREE *handle = (KD_TREE *)arg;
    try
    {
        handle->multi_thread_rebuild();
    }
    catch (...)
    {
        handle->node_capacity_fault.store(true, std::memory_order_release);
    }
    return nullptr;
}

// Builds and publishes selected subtrees, cleaning failed candidates in-place.
template <typename PointType>
void KD_TREE<PointType>::multi_thread_rebuild()
{
    while (true)
    {
        pthread_mutex_lock(&termination_flag_mutex_lock);
        const bool terminated = termination_flag;
        pthread_mutex_unlock(&termination_flag_mutex_lock);
        if (terminated)
            break;

        std::unique_lock<std::mutex> selection_lock(
            rebuild_selection_mutex);
        if (!rebuild_pending)
        {
            selection_lock.unlock();
            usleep(100);
            continue;
        }
        std::unique_lock<std::shared_mutex> tree_lock(
            tree_state_mutex);
        if (Rebuild_Ptr == nullptr)
        {
            rebuild_pending = false;
            tree_lock.unlock();
            selection_lock.unlock();
            usleep(100);
            continue;
        }

        KD_TREE_NODE *old_root_node = *Rebuild_Ptr;
        KD_TREE_NODE *father_ptr = old_root_node->father_ptr;
        KD_TREE_NODE *new_root_node = nullptr;
        bool candidate_published = false;
        try
        {
            Rebuild_PCL_Storage.clear();
            Rebuild_PCL_Storage.reserve(
                static_cast<std::size_t>(old_root_node->TreeSize));
            pthread_mutex_lock(&working_flag_mutex);
            rebuild_flag = true;
            pthread_mutex_lock(&points_deleted_rebuild_mutex_lock);
            try
            {
                flatten(old_root_node, Rebuild_PCL_Storage, MULTI_THREAD_REC);
            }
            catch (...)
            {
                pthread_mutex_unlock(&points_deleted_rebuild_mutex_lock);
                pthread_mutex_unlock(&working_flag_mutex);
                throw;
            }
            pthread_mutex_unlock(&points_deleted_rebuild_mutex_lock);
            pthread_mutex_unlock(&working_flag_mutex);
            tree_lock.unlock();

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
            {
                const std::lock_guard<std::mutex> test_lock(rebuild_test_mutex);
                rebuild_snapshot_ready_for_testing_flag = true;
            }
            while (true)
            {
                {
                    const std::lock_guard<std::mutex> test_lock(
                        rebuild_test_mutex);
                    if (!pause_rebuild_after_snapshot_for_testing)
                        break;
                }
                pthread_mutex_lock(&termination_flag_mutex_lock);
                const bool stop_requested = termination_flag;
                pthread_mutex_unlock(&termination_flag_mutex_lock);
                if (stop_requested)
                {
                    tree_lock.lock();
                    pthread_mutex_lock(&rebuild_logger_mutex_lock);
                    Rebuild_Logger.clear();
                    pthread_mutex_unlock(&rebuild_logger_mutex_lock);
                    Rebuild_Ptr = nullptr;
                    rebuild_pending = false;
                    rebuild_flag = false;
                    {
                        const std::lock_guard<std::mutex> test_lock(
                            rebuild_test_mutex);
                        rebuild_snapshot_ready_for_testing_flag = false;
                        pause_rebuild_after_snapshot_for_testing = false;
                    }
                    tree_lock.unlock();
                    selection_lock.unlock();
                    return;
                }
                usleep(10);
            }
            bool inject_failure = false;
            {
                const std::lock_guard<std::mutex> test_lock(rebuild_test_mutex);
                rebuild_snapshot_ready_for_testing_flag = false;
                inject_failure =
                    fail_next_rebuild_after_snapshot_for_testing_flag;
                fail_next_rebuild_after_snapshot_for_testing_flag = false;
            }
            if (inject_failure)
                throw std::bad_alloc();
#endif

            if (!Rebuild_PCL_Storage.empty())
            {
                BuildTree(
                    &new_root_node,
                    0,
                    static_cast<int>(Rebuild_PCL_Storage.size()) - 1,
                    Rebuild_PCL_Storage,
                    NodeOwnership::RebuildCandidate);
            }
            replay_rebuild_operations(&new_root_node, true);

            tree_lock.lock();
            replay_rebuild_operations(&new_root_node, false);
            const std::size_t old_node_count =
                old_root_node == nullptr
                    ? 0U
                    : static_cast<std::size_t>(old_root_node->TreeSize);
            const std::size_t new_node_count =
                new_root_node == nullptr
                    ? 0U
                    : static_cast<std::size_t>(new_root_node->TreeSize);
            publish_rebuild_node_counts(old_node_count, new_node_count);
            *Rebuild_Ptr = new_root_node;
            candidate_published = true;
            if (new_root_node != nullptr)
                new_root_node->father_ptr = father_ptr;
            if (father_ptr == STATIC_ROOT_NODE)
            {
                STATIC_ROOT_NODE->left_son_ptr = new_root_node;
                Root_Node = new_root_node;
            }
            else
            {
                KD_TREE_NODE *update_root = father_ptr;
                while (update_root != nullptr && update_root != STATIC_ROOT_NODE)
                {
                    Update(update_root);
                    update_root = update_root->father_ptr;
                }
            }
            Rebuild_Ptr = nullptr;
            rebuild_pending = false;
            rebuild_flag = false;
            tree_lock.unlock();
            delete_tree_nodes(&old_root_node, NodeOwnership::DetachedOld);
            selection_lock.unlock();
        }
        catch (...)
        {
            node_capacity_fault.store(true, std::memory_order_release);
            if (!tree_lock.owns_lock())
                tree_lock.lock();
            Rebuild_Ptr = nullptr;
            rebuild_pending = false;
            rebuild_flag = false;
            pthread_mutex_lock(&rebuild_logger_mutex_lock);
            Rebuild_Logger.clear();
            pthread_mutex_unlock(&rebuild_logger_mutex_lock);
            if (!candidate_published)
                delete_tree_nodes(
                    &new_root_node,
                    NodeOwnership::RebuildCandidate);
            else
                delete_tree_nodes(
                    &old_root_node,
                    NodeOwnership::DetachedOld);
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
            {
                const std::lock_guard<std::mutex> test_lock(rebuild_test_mutex);
                rebuild_snapshot_ready_for_testing_flag = false;
                pause_rebuild_after_snapshot_for_testing = false;
                fail_next_rebuild_after_snapshot_for_testing_flag = false;
            }
#endif
            tree_lock.unlock();
            selection_lock.unlock();
        }
        usleep(100);
    }
    printf("Rebuild thread terminated normally\n");
}

// Applies one replay record to a detached candidate; empty roots are valid.
template <typename PointType>
void KD_TREE<PointType>::run_operation(KD_TREE_NODE **root, Operation_Logger_Type operation)
{
    switch (operation.op)
    {
    case ADD_POINT:
        Add_by_point(
            root,
            operation.point,
            false,
            *root == nullptr ? 0 : (*root)->division_axis,
            NodeOwnership::RebuildCandidate);
        break;
    case ADD_BOX:
        Add_by_range(root, operation.boxpoint, false);
        break;
    case DELETE_POINT:
        Delete_by_point(root, operation.point, false);
        break;
    case DELETE_BOX:
        Delete_by_range(root, operation.boxpoint, false, false);
        break;
    case DOWNSAMPLE_DELETE:
        Delete_by_range(root, operation.boxpoint, false, true);
        break;
    case PUSH_DOWN:
        if (*root == nullptr)
            break;
        (*root)->tree_downsample_deleted |= operation.tree_downsample_deleted;
        (*root)->point_downsample_deleted |= operation.tree_downsample_deleted;
        (*root)->tree_deleted = operation.tree_deleted || (*root)->tree_downsample_deleted;
        (*root)->point_deleted = (*root)->tree_deleted || (*root)->point_downsample_deleted;
        if (operation.tree_downsample_deleted)
            (*root)->down_del_num = (*root)->TreeSize;
        if (operation.tree_deleted)
            (*root)->invalid_point_num = (*root)->TreeSize;
        else
            (*root)->invalid_point_num = (*root)->down_del_num;
        (*root)->need_push_down_to_left = true;
        (*root)->need_push_down_to_right = true;
        break;
    default:
        break;
    }
}

// Drains the rebuild FIFO in order, yielding only during detached construction.
template <typename PointType>
void KD_TREE<PointType>::replay_rebuild_operations(
    KD_TREE_NODE **root,
    const bool yield_to_foreground)
{
    std::size_t replayed = 0;
    if (!yield_to_foreground)
    {
        pthread_mutex_lock(&working_flag_mutex);
        pthread_mutex_lock(&rebuild_logger_mutex_lock);
        try
        {
            while (!Rebuild_Logger.empty())
            {
                const Operation_Logger_Type operation = Rebuild_Logger.front();
                Rebuild_Logger.pop();
                run_operation(root, operation);
            }
        }
        catch (...)
        {
            pthread_mutex_unlock(&rebuild_logger_mutex_lock);
            pthread_mutex_unlock(&working_flag_mutex);
            throw;
        }
        pthread_mutex_unlock(&rebuild_logger_mutex_lock);
        pthread_mutex_unlock(&working_flag_mutex);
        return;
    }

    while (true)
    {
        pthread_mutex_lock(&working_flag_mutex);
        pthread_mutex_lock(&rebuild_logger_mutex_lock);
        if (Rebuild_Logger.empty())
        {
            pthread_mutex_unlock(&rebuild_logger_mutex_lock);
            pthread_mutex_unlock(&working_flag_mutex);
            return;
        }
        const Operation_Logger_Type operation = Rebuild_Logger.front();
        Rebuild_Logger.pop();
        pthread_mutex_unlock(&rebuild_logger_mutex_lock);
        pthread_mutex_unlock(&working_flag_mutex);
        run_operation(root, operation);
        ++replayed;
        if (replayed % 10U == 0U)
            usleep(1);
    }
}

// Records one replay operation without throwing from the foreground thread.
template <typename PointType>
void KD_TREE<PointType>::record_rebuild_operation_locked(
    const Operation_Logger_Type &operation)
{
    if (!Rebuild_Logger.try_push(operation))
        rebuild_log_capacity_fault.store(true, std::memory_order_release);
}

// Replaces the complete map only after any selected rebuild has retired.
template <typename PointType>
void KD_TREE<PointType>::Build(PointVector point_cloud)
{
    if (point_cloud.size() > maximum_published_nodes)
        throw std::length_error("ikd build exceeds published node capacity");
    const std::lock_guard<std::mutex> selection_lock(
        rebuild_selection_mutex);
    const std::unique_lock<std::shared_mutex> tree_lock(
        tree_state_mutex);
    Rebuild_Ptr = nullptr;
    rebuild_pending = false;
    rebuild_flag = false;
    pthread_mutex_lock(&rebuild_logger_mutex_lock);
    Rebuild_Logger.clear();
    pthread_mutex_unlock(&rebuild_logger_mutex_lock);
    rebuild_log_capacity_fault.store(false, std::memory_order_release);
    pthread_mutex_lock(&points_deleted_rebuild_mutex_lock);
    PointVector().swap(Points_deleted);
    PointVector().swap(Multithread_Points_deleted);
    deleted_point_cache_count.store(0U, std::memory_order_release);
    pthread_mutex_unlock(&points_deleted_rebuild_mutex_lock);
    PointVector().swap(PCL_Storage);
    PointVector().swap(Rebuild_PCL_Storage);
    Downsample_Storage.clear();
    if (Root_Node != nullptr)
    {
        delete_tree_nodes(&Root_Node, NodeOwnership::Published);
    }
    release_static_root_node();
    if (point_cloud.size() == 0)
        return;
    STATIC_ROOT_NODE = new KD_TREE_NODE;
    InitTreeNode(STATIC_ROOT_NODE);
    BuildTree(
        &STATIC_ROOT_NODE->left_son_ptr,
        0,
        point_cloud.size() - 1,
        point_cloud,
        NodeOwnership::Published);
    Update(STATIC_ROOT_NODE);
    STATIC_ROOT_NODE->TreeSize = 0;
    Root_Node = STATIC_ROOT_NODE->left_son_ptr;
}

// Releases only the synthetic parent whose child tree has already been freed.
template <typename PointType>
void KD_TREE<PointType>::release_static_root_node()
{
    if (STATIC_ROOT_NODE == nullptr)
        return;
    STATIC_ROOT_NODE->left_son_ptr = nullptr;
    STATIC_ROOT_NODE->right_son_ptr = nullptr;
    pthread_mutex_destroy(&STATIC_ROOT_NODE->push_down_mutex_lock);
    delete STATIC_ROOT_NODE;
    STATIC_ROOT_NODE = nullptr;
}

// Executes one fixed five-neighbor query with stack-owned candidate storage.
template <typename PointType>
void KD_TREE<PointType>::Nearest_Search(
    PointType point,
    NearestNeighborResult &result,
    float max_dist)
{
    const std::shared_lock<std::shared_mutex> tree_lock(tree_state_mutex);
    constexpr int k_nearest =
        static_cast<int>(kNearestNeighborCapacity);
    MANUAL_HEAP<2 * kNearestNeighborCapacity> q;
    Search(
        Root_Node,
        k_nearest,
        point,
        q,
        max_dist,
        false,
        false,
        false);
    int k_found = min(k_nearest, int(q.size()));
    result.size = static_cast<std::size_t>(k_found);
    for (int i = 0; i < k_found; i++)
    {
        const std::size_t output_index =
            static_cast<std::size_t>(k_found - i - 1);
        result.points[output_index] = q.top().point;
        result.squared_distances[output_index] = q.top().dist;
        q.pop();
    }
    return;
}

// Copies all points inside one box while published-tree mutation is excluded.
template <typename PointType>
void KD_TREE<PointType>::Box_Search(const BoxPointType &Box_of_Point, PointVector &Storage)
{
    const std::unique_lock<std::shared_mutex> tree_lock(tree_state_mutex);
    Storage.clear();
    Search_by_range(Root_Node, Box_of_Point, Storage);
}

// Copies all points inside one radius while published-tree mutation is excluded.
template <typename PointType>
void KD_TREE<PointType>::Radius_Search(PointType point, const float radius, PointVector &Storage)
{
    const std::unique_lock<std::shared_mutex> tree_lock(tree_state_mutex);
    Storage.clear();
    Search_by_radius(Root_Node, point, radius, Storage);
}

// Serially inserts one batch and logs mutations crossing an active rebuild.
template <typename PointType>
int KD_TREE<PointType>::Add_Points(PointVector &PointToAdd, bool downsample_on)
{
    const std::unique_lock<std::shared_mutex> tree_lock(tree_state_mutex);
    const std::size_t operations_per_point = downsample_on ? 3U : 2U;
    if (PointToAdd.size() >
            kRebuildLogOperationCapacity / operations_per_point ||
        !can_reserve_rebuild_log_operations(
            PointToAdd.size() * operations_per_point))
        throw std::length_error(
            "ikd insertion exceeds rebuild log transaction capacity");
    if (!can_reserve_published_nodes(PointToAdd.size()))
        throw std::length_error("ikd insertion exceeds published node capacity");
    BoxPointType Box_of_Point;
    PointType downsample_result, mid_point;
    bool downsample_switch = downsample_on && DOWNSAMPLE_SWITCH;
    if (downsample_switch && Root_Node != nullptr &&
        Downsample_Storage.capacity() <
            static_cast<std::size_t>(Root_Node->TreeSize))
        Downsample_Storage.reserve(
            static_cast<std::size_t>(Root_Node->TreeSize));
    float min_dist, tmp_dist;
    int tmp_counter = 0;
    for (int i = 0; i < PointToAdd.size(); i++)
    {
        if (downsample_switch)
        {
            Box_of_Point.vertex_min[0] = floor(PointToAdd[i].x / downsample_size) * downsample_size;
            Box_of_Point.vertex_max[0] = Box_of_Point.vertex_min[0] + downsample_size;
            Box_of_Point.vertex_min[1] = floor(PointToAdd[i].y / downsample_size) * downsample_size;
            Box_of_Point.vertex_max[1] = Box_of_Point.vertex_min[1] + downsample_size;
            Box_of_Point.vertex_min[2] = floor(PointToAdd[i].z / downsample_size) * downsample_size;
            Box_of_Point.vertex_max[2] = Box_of_Point.vertex_min[2] + downsample_size;
            mid_point.x = Box_of_Point.vertex_min[0] + (Box_of_Point.vertex_max[0] - Box_of_Point.vertex_min[0]) / 2.0;
            mid_point.y = Box_of_Point.vertex_min[1] + (Box_of_Point.vertex_max[1] - Box_of_Point.vertex_min[1]) / 2.0;
            mid_point.z = Box_of_Point.vertex_min[2] + (Box_of_Point.vertex_max[2] - Box_of_Point.vertex_min[2]) / 2.0;
            Downsample_Storage.clear();
            Search_by_range(Root_Node, Box_of_Point, Downsample_Storage);
            min_dist = calc_dist(PointToAdd[i], mid_point);
            downsample_result = PointToAdd[i];
            for (int index = 0; index < Downsample_Storage.size(); index++)
            {
                tmp_dist = calc_dist(Downsample_Storage[index], mid_point);
                if (tmp_dist < min_dist)
                {
                    min_dist = tmp_dist;
                    downsample_result = Downsample_Storage[index];
                }
            }
            if (Rebuild_Ptr == nullptr || *Rebuild_Ptr != Root_Node)
            {
                if (Downsample_Storage.size() > 1 || same_point(PointToAdd[i], downsample_result))
                {
                    if (Downsample_Storage.size() > 0)
                        Delete_by_range(&Root_Node, Box_of_Point, true, true);
                    Add_by_point(&Root_Node, downsample_result, true, Root_Node->division_axis, NodeOwnership::Published);
                    tmp_counter++;
                }
            }
            else
            {
                if (Downsample_Storage.size() > 1 || same_point(PointToAdd[i], downsample_result))
                {
                    Operation_Logger_Type operation_delete, operation;
                    operation_delete.boxpoint = Box_of_Point;
                    operation_delete.op = DOWNSAMPLE_DELETE;
                    operation.point = downsample_result;
                    operation.op = ADD_POINT;
                    const PthreadMutexGuard working_lock(working_flag_mutex);
                    if (Downsample_Storage.size() > 0)
                        Delete_by_range(&Root_Node, Box_of_Point, false, true);
                    Add_by_point(&Root_Node, downsample_result, false, Root_Node->division_axis, NodeOwnership::Published);
                    tmp_counter++;
                    if (rebuild_flag)
                    {
                        const PthreadMutexGuard logger_lock(
                            rebuild_logger_mutex_lock);
                        if (Downsample_Storage.size() > 0)
                            record_rebuild_operation_locked(operation_delete);
                        record_rebuild_operation_locked(operation);
                    }
                };
            }
        }
        else
        {
            if (Rebuild_Ptr == nullptr || *Rebuild_Ptr != Root_Node)
            {
                Add_by_point(&Root_Node, PointToAdd[i], true, Root_Node->division_axis, NodeOwnership::Published);
            }
            else
            {
                Operation_Logger_Type operation;
                operation.point = PointToAdd[i];
                operation.op = ADD_POINT;
                const PthreadMutexGuard working_lock(working_flag_mutex);
                Add_by_point(&Root_Node, PointToAdd[i], false, Root_Node->division_axis, NodeOwnership::Published);
                if (rebuild_flag)
                {
                    const PthreadMutexGuard logger_lock(
                        rebuild_logger_mutex_lock);
                    record_rebuild_operation_locked(operation);
                }
            }
        }
    }
    return tmp_counter;
}

// Serially restores boxes and logs any active-rebuild intersection.
template <typename PointType>
void KD_TREE<PointType>::Add_Point_Boxes(vector<BoxPointType> &BoxPoints)
{
    const std::unique_lock<std::shared_mutex> tree_lock(tree_state_mutex);
    if (BoxPoints.size() > kRebuildLogOperationCapacity / 2U ||
        !can_reserve_rebuild_log_operations(BoxPoints.size() * 2U))
        throw std::length_error(
            "ikd box restore exceeds rebuild log transaction capacity");
    for (int i = 0; i < BoxPoints.size(); i++)
    {
        if (Rebuild_Ptr == nullptr || *Rebuild_Ptr != Root_Node)
        {
            Add_by_range(&Root_Node, BoxPoints[i], true);
        }
        else
        {
            Operation_Logger_Type operation;
            operation.boxpoint = BoxPoints[i];
            operation.op = ADD_BOX;
            const PthreadMutexGuard working_lock(working_flag_mutex);
            Add_by_range(&Root_Node, BoxPoints[i], false);
            if (rebuild_flag)
            {
                const PthreadMutexGuard logger_lock(
                    rebuild_logger_mutex_lock);
                record_rebuild_operation_locked(operation);
            }
        }
    }
    return;
}

// Serially deletes exact points and logs any active-rebuild intersection.
template <typename PointType>
void KD_TREE<PointType>::Delete_Points(PointVector &PointToDel)
{
    const std::unique_lock<std::shared_mutex> tree_lock(tree_state_mutex);
    if (PointToDel.size() > kRebuildLogOperationCapacity / 2U ||
        !can_reserve_rebuild_log_operations(PointToDel.size() * 2U))
        throw std::length_error(
            "ikd point deletion exceeds rebuild log transaction capacity");
    for (int i = 0; i < PointToDel.size(); i++)
    {
        if (Rebuild_Ptr == nullptr || *Rebuild_Ptr != Root_Node)
        {
            Delete_by_point(&Root_Node, PointToDel[i], true);
        }
        else
        {
            Operation_Logger_Type operation;
            operation.point = PointToDel[i];
            operation.op = DELETE_POINT;
            const PthreadMutexGuard working_lock(working_flag_mutex);
            Delete_by_point(&Root_Node, PointToDel[i], false);
            if (rebuild_flag)
            {
                const PthreadMutexGuard logger_lock(
                    rebuild_logger_mutex_lock);
                record_rebuild_operation_locked(operation);
            }
        }
    }
    return;
}

// Serially deletes boxes and returns the affected valid-point count.
template <typename PointType>
int KD_TREE<PointType>::Delete_Point_Boxes(vector<BoxPointType> &BoxPoints)
{
    const std::unique_lock<std::shared_mutex> tree_lock(tree_state_mutex);
    if (BoxPoints.size() > kRebuildLogOperationCapacity / 2U ||
        !can_reserve_rebuild_log_operations(BoxPoints.size() * 2U))
        throw std::length_error(
            "ikd box deletion exceeds rebuild log transaction capacity");
    int tmp_counter = 0;
    for (int i = 0; i < BoxPoints.size(); i++)
    {
        if (Rebuild_Ptr == nullptr || *Rebuild_Ptr != Root_Node)
        {
            tmp_counter += Delete_by_range(&Root_Node, BoxPoints[i], true, false);
        }
        else
        {
            Operation_Logger_Type operation;
            operation.boxpoint = BoxPoints[i];
            operation.op = DELETE_BOX;
            const PthreadMutexGuard working_lock(working_flag_mutex);
            tmp_counter += Delete_by_range(&Root_Node, BoxPoints[i], false, false);
            if (rebuild_flag)
            {
                const PthreadMutexGuard logger_lock(
                    rebuild_logger_mutex_lock);
                record_rebuild_operation_locked(operation);
            }
        }
    }
    return tmp_counter;
}

// Copies a stable logical map; deferred deletion propagation happens exclusively.
template <typename PointType>
void KD_TREE<PointType>::copy_valid_points(PointVector &points)
{
    const std::unique_lock<std::shared_mutex> tree_lock(tree_state_mutex);
    points.clear();
    flatten(Root_Node, points, NOT_RECORD);
}

// Releases both deleted-value stores under their shared ownership lock.
template <typename PointType>
std::size_t KD_TREE<PointType>::release_removed_points()
{
    pthread_mutex_lock(&points_deleted_rebuild_mutex_lock);
    const std::size_t released =
        Points_deleted.size() + Multithread_Points_deleted.size();
    Points_deleted.clear();
    Multithread_Points_deleted.clear();
    {
        const std::lock_guard<std::mutex> statistics_lock(
            node_statistics_mutex);
        deleted_point_cache_count.store(0U, std::memory_order_release);
    }
    pthread_mutex_unlock(&points_deleted_rebuild_mutex_lock);
    return released;
}

// Checks one serialized transaction while the background may only consume.
template <typename PointType>
bool KD_TREE<PointType>::can_reserve_rebuild_log_operations(
    const std::size_t operation_count)
{
    if (rebuild_log_capacity_fault.load(std::memory_order_acquire))
        return false;
    pthread_mutex_lock(&rebuild_logger_mutex_lock);
    const bool accepted = Rebuild_Logger.can_accept(operation_count);
    pthread_mutex_unlock(&rebuild_logger_mutex_lock);
    return accepted;
}

// Checks the whole worst-case foreground addition without changing counters.
template <typename PointType>
bool KD_TREE<PointType>::can_reserve_published_nodes(
    const std::size_t node_count) const
{
    if (node_capacity_fault.load(std::memory_order_acquire))
        return false;
    const std::size_t published =
        published_node_count.load(std::memory_order_acquire);
    return published <= maximum_published_nodes &&
           node_count <= maximum_published_nodes - published;
}

// Reads only the closed capacity latches for per-query fail-stop checks.
template <typename PointType>
bool KD_TREE<PointType>::capacity_faulted() const noexcept
{
    return rebuild_log_capacity_fault.load(std::memory_order_acquire) ||
           node_capacity_fault.load(std::memory_order_acquire);
}

// Copies independent atomic ownership counters and their hard live limit.
template <typename PointType>
typename KD_TREE<PointType>::NodeStatistics
KD_TREE<PointType>::node_statistics() const
{
    const std::shared_lock<std::shared_mutex> tree_lock(tree_state_mutex);
    const std::lock_guard<std::mutex> statistics_lock(
        node_statistics_mutex);
    NodeStatistics result;
    result.published_tree_size =
        Root_Node == nullptr
            ? 0U
            : static_cast<std::size_t>(Root_Node->TreeSize);
    result.valid_published_points =
        Root_Node == nullptr
            ? 0U
            : static_cast<std::size_t>(
                  Root_Node->TreeSize - Root_Node->invalid_point_num);
    result.published =
        published_node_count.load(std::memory_order_acquire);
    result.rebuild_candidate =
        rebuild_candidate_node_count.load(std::memory_order_acquire);
    result.detached_old_pending_delete =
        detached_old_node_count.load(std::memory_order_acquire);
    result.live = live_node_count.load(std::memory_order_acquire);
    result.live_high_water =
        live_node_high_water.load(std::memory_order_acquire);
    result.live_limit = maximum_live_nodes;
    result.deleted_point_cache =
        deleted_point_cache_count.load(std::memory_order_acquire);
    result.deleted_point_cache_high_water =
        deleted_point_cache_high_water.load(std::memory_order_acquire);
    result.deleted_point_cache_limit = maximum_published_nodes;
    result.synchronous_rebuild_storage_points = PCL_Storage.size();
    result.synchronous_rebuild_storage_capacity = PCL_Storage.capacity();
    result.asynchronous_rebuild_storage_points =
        Rebuild_PCL_Storage.size();
    result.asynchronous_rebuild_storage_capacity =
        Rebuild_PCL_Storage.capacity();
    result.downsample_search_points = Downsample_Storage.size();
    result.downsample_search_capacity = Downsample_Storage.capacity();
    result.capacity_faulted =
        node_capacity_fault.load(std::memory_order_acquire);
    return result;
}

// Copies logger state under its mutex and the fault latch with acquire order.
template <typename PointType>
typename KD_TREE<PointType>::RebuildLogStatistics
KD_TREE<PointType>::rebuild_log_statistics()
{
    pthread_mutex_lock(&rebuild_logger_mutex_lock);
    RebuildLogStatistics result;
    result.operations = Rebuild_Logger.size();
    result.high_watermark = Rebuild_Logger.high_watermark();
    result.limit = Rebuild_Logger.capacity();
    pthread_mutex_unlock(&rebuild_logger_mutex_lock);
    result.capacity_faulted =
        rebuild_log_capacity_fault.load(std::memory_order_acquire);
    return result;
}

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
// Fills a prechecked exact prefix while no production rebuild is active.
template <typename PointType>
bool KD_TREE<PointType>::fill_rebuild_log_for_testing(
    const std::size_t operation_count)
{
    pthread_mutex_lock(&rebuild_logger_mutex_lock);
    if (!Rebuild_Logger.can_accept(operation_count))
    {
        pthread_mutex_unlock(&rebuild_logger_mutex_lock);
        return false;
    }
    const Operation_Logger_Type operation{};
    for (std::size_t index = 0; index < operation_count; ++index)
        Rebuild_Logger.try_push(operation);
    pthread_mutex_unlock(&rebuild_logger_mutex_lock);
    return true;
}

// Arms a deterministic pause before any detached candidate allocation begins.
template <typename PointType>
void KD_TREE<PointType>::pause_next_rebuild_after_snapshot_for_testing()
{
    const std::lock_guard<std::mutex> test_lock(rebuild_test_mutex);
    rebuild_snapshot_ready_for_testing_flag = false;
    pause_rebuild_after_snapshot_for_testing = true;
}

// Selects the published root using the same ownership order as production.
template <typename PointType>
bool KD_TREE<PointType>::request_root_rebuild_for_testing()
{
    const std::lock_guard<std::mutex> selection_lock(
        rebuild_selection_mutex);
    const std::unique_lock<std::shared_mutex> tree_lock(
        tree_state_mutex);
    if (Root_Node == nullptr || Rebuild_Ptr != nullptr)
        return false;
    Rebuild_Ptr = &Root_Node;
    rebuild_pending = true;
    return true;
}

// Reads the snapshot-ready test handshake without touching production state.
template <typename PointType>
bool KD_TREE<PointType>::rebuild_snapshot_ready_for_testing() const
{
    const std::lock_guard<std::mutex> test_lock(rebuild_test_mutex);
    return rebuild_snapshot_ready_for_testing_flag;
}

// Releases only the test pause; the production worker owns all later state.
template <typename PointType>
void KD_TREE<PointType>::resume_rebuild_after_snapshot_for_testing()
{
    const std::lock_guard<std::mutex> test_lock(rebuild_test_mutex);
    pause_rebuild_after_snapshot_for_testing = false;
}

// Requests one deterministic allocation-style failure in the rebuild worker.
template <typename PointType>
void KD_TREE<PointType>::fail_next_rebuild_after_snapshot_for_testing()
{
    const std::lock_guard<std::mutex> test_lock(rebuild_test_mutex);
    fail_next_rebuild_after_snapshot_for_testing_flag = true;
}

// Requests one foreground capacity exception from physical-node creation.
template <typename PointType>
void KD_TREE<PointType>::fail_next_published_node_allocation_for_testing()
{
    fail_next_published_node_allocation_for_testing_flag.store(
        true,
        std::memory_order_release);
}

// Produces one real bounded-log overflow while the worker is test-paused.
template <typename PointType>
void KD_TREE<PointType>::fault_rebuild_log_for_testing()
{
    pthread_mutex_lock(&rebuild_logger_mutex_lock);
    const Operation_Logger_Type operation{};
    while (Rebuild_Logger.try_push(operation))
    {
    }
    record_rebuild_operation_locked(operation);
    pthread_mutex_unlock(&rebuild_logger_mutex_lock);
}

// Copies whether a root is selected while holding the published-tree lock.
template <typename PointType>
bool KD_TREE<PointType>::rebuild_active_for_testing() const
{
    const std::shared_lock<std::shared_mutex> tree_lock(tree_state_mutex);
    return Rebuild_Ptr != nullptr ||
           rebuild_candidate_node_count.load(std::memory_order_acquire) != 0U ||
           detached_old_node_count.load(std::memory_order_acquire) != 0U;
}
#endif

// Builds Storage[l..r] under exclusive graph ownership; cleans and rethrows.
template <typename PointType>
void KD_TREE<PointType>::BuildTree(KD_TREE_NODE **root, int l, int r, PointVector &Storage, NodeOwnership ownership)
{
    if (l > r)
        return;
    *root = create_tree_node(ownership);
    try
    {
        InitTreeNode(*root);
        int mid = (l + r) >> 1;
        int div_axis = 0;
        int i;
        // Find the best division Axis
        float min_value[3] = {INFINITY, INFINITY, INFINITY};
        float max_value[3] = {-INFINITY, -INFINITY, -INFINITY};
        float dim_range[3] = {0, 0, 0};
        for (i = l; i <= r; i++)
        {
            min_value[0] = min(min_value[0], Storage[i].x);
            min_value[1] = min(min_value[1], Storage[i].y);
            min_value[2] = min(min_value[2], Storage[i].z);
            max_value[0] = max(max_value[0], Storage[i].x);
            max_value[1] = max(max_value[1], Storage[i].y);
            max_value[2] = max(max_value[2], Storage[i].z);
        }
        // Select the longest dimension as division axis
        for (i = 0; i < 3; i++)
            dim_range[i] = max_value[i] - min_value[i];
        for (i = 1; i < 3; i++)
            if (dim_range[i] > dim_range[div_axis])
                div_axis = i;
        // Divide by the division axis and recursively build.

        (*root)->division_axis = div_axis;
        switch (div_axis)
        {
        case 0:
            nth_element(begin(Storage) + l, begin(Storage) + mid, begin(Storage) + r + 1, point_cmp_x);
            break;
        case 1:
            nth_element(begin(Storage) + l, begin(Storage) + mid, begin(Storage) + r + 1, point_cmp_y);
            break;
        case 2:
            nth_element(begin(Storage) + l, begin(Storage) + mid, begin(Storage) + r + 1, point_cmp_z);
            break;
        default:
            nth_element(begin(Storage) + l, begin(Storage) + mid, begin(Storage) + r + 1, point_cmp_x);
            break;
        }
        (*root)->point = Storage[mid];
        BuildTree(&(*root)->left_son_ptr, l, mid - 1, Storage, ownership);
        BuildTree(&(*root)->right_son_ptr, mid + 1, r, Storage, ownership);
        Update((*root));
    }
    catch (...)
    {
        delete_tree_nodes(root, ownership);
        throw;
    }
    return;
}

// Selects the largest eligible subtree without waiting behind an active rebuild.
template <typename PointType>
void KD_TREE<PointType>::Rebuild(KD_TREE_NODE **root)
{
    KD_TREE_NODE *father_ptr;
    if ((*root)->TreeSize >= Multi_Thread_Rebuild_Point_Num)
    {
        std::unique_lock<std::mutex> selection_lock(
            rebuild_selection_mutex,
            std::try_to_lock);
        if (selection_lock.owns_lock())
        {
            if (Rebuild_Ptr == nullptr || ((*root)->TreeSize > (*Rebuild_Ptr)->TreeSize))
            {
                Rebuild_Ptr = root;
                rebuild_pending = true;
            }
        }
    }
    else
    {
        father_ptr = (*root)->father_ptr;
        const bool replaces_root = *root == Root_Node;
        PCL_Storage.clear();
        PCL_Storage.reserve(
            static_cast<std::size_t>((*root)->TreeSize));
        flatten(*root, PCL_Storage, DELETE_POINTS_REC);
        delete_tree_nodes(root, NodeOwnership::Published);
        if (!PCL_Storage.empty())
        {
            BuildTree(
                root,
                0,
                static_cast<int>(PCL_Storage.size()) - 1,
                PCL_Storage,
                NodeOwnership::Published);
        }
        if (*root != nullptr)
            (*root)->father_ptr = father_ptr;
        if (replaces_root)
        {
            Root_Node = *root;
            STATIC_ROOT_NODE->left_son_ptr = *root;
        }
    }
    return;
}

// Cancels an undersized selection unless the worker already owns its token.
template <typename PointType>
void KD_TREE<PointType>::cancel_rebuild_if_small_locked(KD_TREE_NODE **root)
{
    if (*root == nullptr ||
        (*root)->TreeSize >= Multi_Thread_Rebuild_Point_Num)
        return;
    std::unique_lock<std::mutex> selection_lock(
        rebuild_selection_mutex,
        std::try_to_lock);
    if (selection_lock.owns_lock() &&
        Rebuild_Ptr != nullptr &&
        *Rebuild_Ptr == *root)
    {
        Rebuild_Ptr = nullptr;
        rebuild_pending = false;
    }
}

// Deletes one box inside the caller's exclusive published/candidate graph.
template <typename PointType>
int KD_TREE<PointType>::Delete_by_range(KD_TREE_NODE **root, BoxPointType boxpoint, bool allow_rebuild, bool is_downsample)
{
    if ((*root) == nullptr || (*root)->tree_deleted)
        return 0;
    Push_Down(*root);
    int tmp_counter = 0;
    if (boxpoint.vertex_max[0] <= (*root)->node_range_x[0] || boxpoint.vertex_min[0] > (*root)->node_range_x[1])
        return 0;
    if (boxpoint.vertex_max[1] <= (*root)->node_range_y[0] || boxpoint.vertex_min[1] > (*root)->node_range_y[1])
        return 0;
    if (boxpoint.vertex_max[2] <= (*root)->node_range_z[0] || boxpoint.vertex_min[2] > (*root)->node_range_z[1])
        return 0;
    if (boxpoint.vertex_min[0] <= (*root)->node_range_x[0] && boxpoint.vertex_max[0] > (*root)->node_range_x[1] && boxpoint.vertex_min[1] <= (*root)->node_range_y[0] && boxpoint.vertex_max[1] > (*root)->node_range_y[1] && boxpoint.vertex_min[2] <= (*root)->node_range_z[0] && boxpoint.vertex_max[2] > (*root)->node_range_z[1])
    {
        (*root)->tree_deleted = true;
        (*root)->point_deleted = true;
        (*root)->need_push_down_to_left = true;
        (*root)->need_push_down_to_right = true;
        tmp_counter = (*root)->TreeSize - (*root)->invalid_point_num;
        (*root)->invalid_point_num = (*root)->TreeSize;
        if (is_downsample)
        {
            (*root)->tree_downsample_deleted = true;
            (*root)->point_downsample_deleted = true;
            (*root)->down_del_num = (*root)->TreeSize;
        }
        return tmp_counter;
    }
    if (!(*root)->point_deleted && boxpoint.vertex_min[0] <= (*root)->point.x && boxpoint.vertex_max[0] > (*root)->point.x && boxpoint.vertex_min[1] <= (*root)->point.y && boxpoint.vertex_max[1] > (*root)->point.y && boxpoint.vertex_min[2] <= (*root)->point.z && boxpoint.vertex_max[2] > (*root)->point.z)
    {
        (*root)->point_deleted = true;
        tmp_counter += 1;
        if (is_downsample)
            (*root)->point_downsample_deleted = true;
    }
    Operation_Logger_Type delete_box_log;
    struct timespec Timeout;
    if (is_downsample)
        delete_box_log.op = DOWNSAMPLE_DELETE;
    else
        delete_box_log.op = DELETE_BOX;
    delete_box_log.boxpoint = boxpoint;
    if ((Rebuild_Ptr == nullptr) || (*root)->left_son_ptr != *Rebuild_Ptr)
    {
        tmp_counter += Delete_by_range(&((*root)->left_son_ptr), boxpoint, allow_rebuild, is_downsample);
    }
    else
    {
        const PthreadMutexGuard working_lock(working_flag_mutex);
        tmp_counter += Delete_by_range(&((*root)->left_son_ptr), boxpoint, false, is_downsample);
        if (rebuild_flag)
        {
            const PthreadMutexGuard logger_lock(rebuild_logger_mutex_lock);
            record_rebuild_operation_locked(delete_box_log);
        }
    }
    if ((Rebuild_Ptr == nullptr) || (*root)->right_son_ptr != *Rebuild_Ptr)
    {
        tmp_counter += Delete_by_range(&((*root)->right_son_ptr), boxpoint, allow_rebuild, is_downsample);
    }
    else
    {
        const PthreadMutexGuard working_lock(working_flag_mutex);
        tmp_counter += Delete_by_range(&((*root)->right_son_ptr), boxpoint, false, is_downsample);
        if (rebuild_flag)
        {
            const PthreadMutexGuard logger_lock(rebuild_logger_mutex_lock);
            record_rebuild_operation_locked(delete_box_log);
        }
    }
    Update(*root);
    cancel_rebuild_if_small_locked(root);
    bool need_rebuild = allow_rebuild & Criterion_Check((*root));
    if (need_rebuild)
        Rebuild(root);
    return tmp_counter;
}

// Deletes one exact point inside the caller's exclusive graph transaction.
template <typename PointType>
void KD_TREE<PointType>::Delete_by_point(KD_TREE_NODE **root, PointType point, bool allow_rebuild)
{
    if ((*root) == nullptr || (*root)->tree_deleted)
        return;
    Push_Down(*root);
    if (same_point((*root)->point, point) && !(*root)->point_deleted)
    {
        (*root)->point_deleted = true;
        (*root)->invalid_point_num += 1;
        if ((*root)->invalid_point_num == (*root)->TreeSize)
            (*root)->tree_deleted = true;
        return;
    }
    Operation_Logger_Type delete_log;
    struct timespec Timeout;
    delete_log.op = DELETE_POINT;
    delete_log.point = point;
    if (((*root)->division_axis == 0 && point.x < (*root)->point.x) || ((*root)->division_axis == 1 && point.y < (*root)->point.y) || ((*root)->division_axis == 2 && point.z < (*root)->point.z))
    {
        if ((Rebuild_Ptr == nullptr) || (*root)->left_son_ptr != *Rebuild_Ptr)
        {
            Delete_by_point(&(*root)->left_son_ptr, point, allow_rebuild);
        }
        else
        {
            const PthreadMutexGuard working_lock(working_flag_mutex);
            Delete_by_point(&(*root)->left_son_ptr, point, false);
            if (rebuild_flag)
            {
                const PthreadMutexGuard logger_lock(
                    rebuild_logger_mutex_lock);
                record_rebuild_operation_locked(delete_log);
            }
        }
    }
    else
    {
        if ((Rebuild_Ptr == nullptr) || (*root)->right_son_ptr != *Rebuild_Ptr)
        {
            Delete_by_point(&(*root)->right_son_ptr, point, allow_rebuild);
        }
        else
        {
            const PthreadMutexGuard working_lock(working_flag_mutex);
            Delete_by_point(&(*root)->right_son_ptr, point, false);
            if (rebuild_flag)
            {
                const PthreadMutexGuard logger_lock(
                    rebuild_logger_mutex_lock);
                record_rebuild_operation_locked(delete_log);
            }
        }
    }
    Update(*root);
    cancel_rebuild_if_small_locked(root);
    bool need_rebuild = allow_rebuild & Criterion_Check((*root));
    if (need_rebuild)
        Rebuild(root);
    return;
}

// Restores one box inside the caller's exclusive graph transaction.
template <typename PointType>
void KD_TREE<PointType>::Add_by_range(KD_TREE_NODE **root, BoxPointType boxpoint, bool allow_rebuild)
{
    if ((*root) == nullptr)
        return;
    Push_Down(*root);
    if (boxpoint.vertex_max[0] <= (*root)->node_range_x[0] || boxpoint.vertex_min[0] > (*root)->node_range_x[1])
        return;
    if (boxpoint.vertex_max[1] <= (*root)->node_range_y[0] || boxpoint.vertex_min[1] > (*root)->node_range_y[1])
        return;
    if (boxpoint.vertex_max[2] <= (*root)->node_range_z[0] || boxpoint.vertex_min[2] > (*root)->node_range_z[1])
        return;
    if (boxpoint.vertex_min[0] <= (*root)->node_range_x[0] && boxpoint.vertex_max[0] > (*root)->node_range_x[1] && boxpoint.vertex_min[1] <= (*root)->node_range_y[0] && boxpoint.vertex_max[1] > (*root)->node_range_y[1] && boxpoint.vertex_min[2] <= (*root)->node_range_z[0] && boxpoint.vertex_max[2] > (*root)->node_range_z[1])
    {
        (*root)->tree_deleted = false || (*root)->tree_downsample_deleted;
        (*root)->point_deleted = false || (*root)->point_downsample_deleted;
        (*root)->need_push_down_to_left = true;
        (*root)->need_push_down_to_right = true;
        (*root)->invalid_point_num = (*root)->down_del_num;
        return;
    }
    if (boxpoint.vertex_min[0] <= (*root)->point.x && boxpoint.vertex_max[0] > (*root)->point.x && boxpoint.vertex_min[1] <= (*root)->point.y && boxpoint.vertex_max[1] > (*root)->point.y && boxpoint.vertex_min[2] <= (*root)->point.z && boxpoint.vertex_max[2] > (*root)->point.z)
    {
        (*root)->point_deleted = (*root)->point_downsample_deleted;
    }
    Operation_Logger_Type add_box_log;
    struct timespec Timeout;
    add_box_log.op = ADD_BOX;
    add_box_log.boxpoint = boxpoint;
    if ((Rebuild_Ptr == nullptr) || (*root)->left_son_ptr != *Rebuild_Ptr)
    {
        Add_by_range(&((*root)->left_son_ptr), boxpoint, allow_rebuild);
    }
    else
    {
        const PthreadMutexGuard working_lock(working_flag_mutex);
        Add_by_range(&((*root)->left_son_ptr), boxpoint, false);
        if (rebuild_flag)
        {
            const PthreadMutexGuard logger_lock(rebuild_logger_mutex_lock);
            record_rebuild_operation_locked(add_box_log);
        }
    }
    if ((Rebuild_Ptr == nullptr) || (*root)->right_son_ptr != *Rebuild_Ptr)
    {
        Add_by_range(&((*root)->right_son_ptr), boxpoint, allow_rebuild);
    }
    else
    {
        const PthreadMutexGuard working_lock(working_flag_mutex);
        Add_by_range(&((*root)->right_son_ptr), boxpoint, false);
        if (rebuild_flag)
        {
            const PthreadMutexGuard logger_lock(rebuild_logger_mutex_lock);
            record_rebuild_operation_locked(add_box_log);
        }
    }
    Update(*root);
    cancel_rebuild_if_small_locked(root);
    bool need_rebuild = allow_rebuild & Criterion_Check((*root));
    if (need_rebuild)
        Rebuild(root);
    return;
}

// Inserts one point inside the caller's exclusive graph transaction.
template <typename PointType>
void KD_TREE<PointType>::Add_by_point(KD_TREE_NODE **root, PointType point, bool allow_rebuild, int father_axis, NodeOwnership ownership)
{
    if (*root == nullptr)
    {
        *root = create_tree_node(ownership);
        InitTreeNode(*root);
        (*root)->point = point;
        (*root)->division_axis = (father_axis + 1) % 3;
        Update(*root);
        return;
    }
    Operation_Logger_Type add_log;
    struct timespec Timeout;
    add_log.op = ADD_POINT;
    add_log.point = point;
    Push_Down(*root);
    if (((*root)->division_axis == 0 && point.x < (*root)->point.x) || ((*root)->division_axis == 1 && point.y < (*root)->point.y) || ((*root)->division_axis == 2 && point.z < (*root)->point.z))
    {
        if ((Rebuild_Ptr == nullptr) || (*root)->left_son_ptr != *Rebuild_Ptr)
        {
            Add_by_point(&(*root)->left_son_ptr, point, allow_rebuild, (*root)->division_axis, ownership);
        }
        else
        {
            const PthreadMutexGuard working_lock(working_flag_mutex);
            Add_by_point(&(*root)->left_son_ptr, point, false, (*root)->division_axis, ownership);
            if (rebuild_flag)
            {
                const PthreadMutexGuard logger_lock(
                    rebuild_logger_mutex_lock);
                record_rebuild_operation_locked(add_log);
            }
        }
    }
    else
    {
        if ((Rebuild_Ptr == nullptr) || (*root)->right_son_ptr != *Rebuild_Ptr)
        {
            Add_by_point(&(*root)->right_son_ptr, point, allow_rebuild, (*root)->division_axis, ownership);
        }
        else
        {
            const PthreadMutexGuard working_lock(working_flag_mutex);
            Add_by_point(&(*root)->right_son_ptr, point, false, (*root)->division_axis, ownership);
            if (rebuild_flag)
            {
                const PthreadMutexGuard logger_lock(
                    rebuild_logger_mutex_lock);
                record_rebuild_operation_locked(add_log);
            }
        }
    }
    Update(*root);
    cancel_rebuild_if_small_locked(root);
    bool need_rebuild = allow_rebuild & Criterion_Check((*root));
    if (need_rebuild)
        Rebuild(root);
    return;
}

// Traverses one subtree and maintains the call-owned farthest-first heap.
template <typename PointType>
void KD_TREE<PointType>::Search(
    KD_TREE_NODE *root,
    int k_nearest,
    PointType point,
    MANUAL_HEAP<2 * kNearestNeighborCapacity> &q,
    float max_dist,
    bool apply_parent_flags,
    bool parent_tree_deleted,
    bool parent_tree_downsample_deleted)
{
    if (root == nullptr)
        return;
    const bool tree_downsample_deleted =
        apply_parent_flags
            ? root->tree_downsample_deleted ||
                  parent_tree_downsample_deleted
            : root->tree_downsample_deleted;
    const bool tree_deleted =
        apply_parent_flags
            ? parent_tree_deleted || tree_downsample_deleted
            : root->tree_deleted;
    if (tree_deleted)
        return;
    float cur_dist = calc_box_dist(root, point);
    float max_dist_sqr = max_dist * max_dist;
    if (cur_dist > max_dist_sqr)
        return;
    const bool point_downsample_deleted =
        apply_parent_flags
            ? root->point_downsample_deleted ||
                  parent_tree_downsample_deleted
            : root->point_downsample_deleted;
    const bool point_deleted =
        apply_parent_flags
            ? tree_deleted || point_downsample_deleted
            : root->point_deleted;
    if (!point_deleted)
    {
        float dist = calc_dist(point, root->point);
        if (dist <= max_dist_sqr && (q.size() < k_nearest || dist < q.top().dist))
        {
            if (q.size() >= k_nearest)
                q.pop();
            PointType_CMP current_point{root->point, dist};
            q.push(current_point);
        }
    }
    KD_TREE_NODE *left_son_ptr = root->left_son_ptr;
    KD_TREE_NODE *right_son_ptr = root->right_son_ptr;
    const bool apply_left_flags =
        apply_parent_flags || root->need_push_down_to_left;
    const bool apply_right_flags =
        apply_parent_flags || root->need_push_down_to_right;
    float dist_left_node = calc_box_dist(left_son_ptr, point);
    float dist_right_node = calc_box_dist(right_son_ptr, point);
    if (q.size() < k_nearest ||
        (dist_left_node < q.top().dist && dist_right_node < q.top().dist))
    {
        if (dist_left_node <= dist_right_node)
        {
            Search(
                left_son_ptr,
                k_nearest,
                point,
                q,
                max_dist,
                apply_left_flags,
                tree_deleted,
                tree_downsample_deleted);
            if (q.size() < k_nearest || dist_right_node < q.top().dist)
                Search(
                    right_son_ptr,
                    k_nearest,
                    point,
                    q,
                    max_dist,
                    apply_right_flags,
                    tree_deleted,
                    tree_downsample_deleted);
        }
        else
        {
            Search(
                right_son_ptr,
                k_nearest,
                point,
                q,
                max_dist,
                apply_right_flags,
                tree_deleted,
                tree_downsample_deleted);
            if (q.size() < k_nearest || dist_left_node < q.top().dist)
                Search(
                    left_son_ptr,
                    k_nearest,
                    point,
                    q,
                    max_dist,
                    apply_left_flags,
                    tree_deleted,
                    tree_downsample_deleted);
        }
    }
    else
    {
        if (dist_left_node < q.top().dist)
            Search(
                left_son_ptr,
                k_nearest,
                point,
                q,
                max_dist,
                apply_left_flags,
                tree_deleted,
                tree_downsample_deleted);
        if (dist_right_node < q.top().dist)
            Search(
                right_son_ptr,
                k_nearest,
                point,
                q,
                max_dist,
                apply_right_flags,
                tree_deleted,
                tree_downsample_deleted);
    }
    return;
}

// Traverses one stable subtree and appends points inside the half-open box.
template <typename PointType>
void KD_TREE<PointType>::Search_by_range(KD_TREE_NODE *root, BoxPointType boxpoint, PointVector &Storage)
{
    if (root == nullptr)
        return;
    Push_Down(root);
    if (boxpoint.vertex_max[0] <= root->node_range_x[0] || boxpoint.vertex_min[0] > root->node_range_x[1])
        return;
    if (boxpoint.vertex_max[1] <= root->node_range_y[0] || boxpoint.vertex_min[1] > root->node_range_y[1])
        return;
    if (boxpoint.vertex_max[2] <= root->node_range_z[0] || boxpoint.vertex_min[2] > root->node_range_z[1])
        return;
    if (boxpoint.vertex_min[0] <= root->node_range_x[0] && boxpoint.vertex_max[0] > root->node_range_x[1] && boxpoint.vertex_min[1] <= root->node_range_y[0] && boxpoint.vertex_max[1] > root->node_range_y[1] && boxpoint.vertex_min[2] <= root->node_range_z[0] && boxpoint.vertex_max[2] > root->node_range_z[1])
    {
        flatten(root, Storage, NOT_RECORD);
        return;
    }
    if (boxpoint.vertex_min[0] <= root->point.x && boxpoint.vertex_max[0] > root->point.x && boxpoint.vertex_min[1] <= root->point.y && boxpoint.vertex_max[1] > root->point.y && boxpoint.vertex_min[2] <= root->point.z && boxpoint.vertex_max[2] > root->point.z)
    {
        if (!root->point_deleted)
            append_bounded_point(Storage, root->point);
    }
    Search_by_range(root->left_son_ptr, boxpoint, Storage);
    Search_by_range(root->right_son_ptr, boxpoint, Storage);
    return;
}

// Traverses one stable subtree and appends points within the inclusive radius.
template <typename PointType>
void KD_TREE<PointType>::Search_by_radius(KD_TREE_NODE *root, PointType point, float radius, PointVector &Storage)
{
    if (root == nullptr)
        return;
    Push_Down(root);
    PointType range_center;
    range_center.x = (root->node_range_x[0] + root->node_range_x[1]) * 0.5;
    range_center.y = (root->node_range_y[0] + root->node_range_y[1]) * 0.5;
    range_center.z = (root->node_range_z[0] + root->node_range_z[1]) * 0.5;
    float dist = sqrt(calc_dist(range_center, point));
    if (dist > radius + sqrt(root->radius_sq)) return;
    if (dist <= radius - sqrt(root->radius_sq))
    {
        flatten(root, Storage, NOT_RECORD);
        return;
    }
    if (!root->point_deleted && calc_dist(root->point, point) <= radius * radius){
        append_bounded_point(Storage, root->point);
    }
    Search_by_radius(root->left_son_ptr, point, radius, Storage);
    Search_by_radius(root->right_son_ptr, point, radius, Storage);
    return;
}

template <typename PointType>
bool KD_TREE<PointType>::Criterion_Check(KD_TREE_NODE *root)
{
    if (root->TreeSize <= Minimal_Unbalanced_Tree_Size)
    {
        return false;
    }
    float balance_evaluation = 0.0f;
    float delete_evaluation = 0.0f;
    KD_TREE_NODE *son_ptr = root->left_son_ptr;
    if (son_ptr == nullptr)
        son_ptr = root->right_son_ptr;
    delete_evaluation = float(root->invalid_point_num) / root->TreeSize;
    balance_evaluation = float(son_ptr->TreeSize) / (root->TreeSize - 1);
    if (delete_evaluation > delete_criterion_param)
    {
        return true;
    }
    if (balance_evaluation > balance_criterion_param || balance_evaluation < 1 - balance_criterion_param)
    {
        return true;
    }
    return false;
}

// Propagates deferred deletion flags and logs crossings of a detached rebuild.
template <typename PointType>
void KD_TREE<PointType>::Push_Down(KD_TREE_NODE *root)
{
    if (root == nullptr)
        return;
    Operation_Logger_Type operation;
    operation.op = PUSH_DOWN;
    operation.tree_deleted = root->tree_deleted;
    operation.tree_downsample_deleted = root->tree_downsample_deleted;
    if (root->need_push_down_to_left && root->left_son_ptr != nullptr)
    {
        pthread_mutex_lock(&(root->left_son_ptr->push_down_mutex_lock));
        if (Rebuild_Ptr == nullptr || *Rebuild_Ptr != root->left_son_ptr)
        {
            root->left_son_ptr->tree_downsample_deleted |= root->tree_downsample_deleted;
            root->left_son_ptr->point_downsample_deleted |= root->tree_downsample_deleted;
            root->left_son_ptr->tree_deleted = root->tree_deleted || root->left_son_ptr->tree_downsample_deleted;
            root->left_son_ptr->point_deleted = root->left_son_ptr->tree_deleted || root->left_son_ptr->point_downsample_deleted;
            if (root->tree_downsample_deleted)
                root->left_son_ptr->down_del_num = root->left_son_ptr->TreeSize;
            if (root->tree_deleted)
                root->left_son_ptr->invalid_point_num = root->left_son_ptr->TreeSize;
            else
                root->left_son_ptr->invalid_point_num = root->left_son_ptr->down_del_num;
            root->left_son_ptr->need_push_down_to_left = true;
            root->left_son_ptr->need_push_down_to_right = true;
            root->need_push_down_to_left = false;
        }
        else
        {
            pthread_mutex_lock(&working_flag_mutex);
            root->left_son_ptr->tree_downsample_deleted |= root->tree_downsample_deleted;
            root->left_son_ptr->point_downsample_deleted |= root->tree_downsample_deleted;
            root->left_son_ptr->tree_deleted = root->tree_deleted || root->left_son_ptr->tree_downsample_deleted;
            root->left_son_ptr->point_deleted = root->left_son_ptr->tree_deleted || root->left_son_ptr->point_downsample_deleted;
            if (root->tree_downsample_deleted)
                root->left_son_ptr->down_del_num = root->left_son_ptr->TreeSize;
            if (root->tree_deleted)
                root->left_son_ptr->invalid_point_num = root->left_son_ptr->TreeSize;
            else
                root->left_son_ptr->invalid_point_num = root->left_son_ptr->down_del_num;
            root->left_son_ptr->need_push_down_to_left = true;
            root->left_son_ptr->need_push_down_to_right = true;
            if (rebuild_flag)
            {
                pthread_mutex_lock(&rebuild_logger_mutex_lock);
                record_rebuild_operation_locked(operation);
                pthread_mutex_unlock(&rebuild_logger_mutex_lock);
            }
            root->need_push_down_to_left = false;
            pthread_mutex_unlock(&working_flag_mutex);
        }
        pthread_mutex_unlock(&(root->left_son_ptr->push_down_mutex_lock));
    }
    if (root->need_push_down_to_right && root->right_son_ptr != nullptr)
    {
        pthread_mutex_lock(&(root->right_son_ptr->push_down_mutex_lock));
        if (Rebuild_Ptr == nullptr || *Rebuild_Ptr != root->right_son_ptr)
        {
            root->right_son_ptr->tree_downsample_deleted |= root->tree_downsample_deleted;
            root->right_son_ptr->point_downsample_deleted |= root->tree_downsample_deleted;
            root->right_son_ptr->tree_deleted = root->tree_deleted || root->right_son_ptr->tree_downsample_deleted;
            root->right_son_ptr->point_deleted = root->right_son_ptr->tree_deleted || root->right_son_ptr->point_downsample_deleted;
            if (root->tree_downsample_deleted)
                root->right_son_ptr->down_del_num = root->right_son_ptr->TreeSize;
            if (root->tree_deleted)
                root->right_son_ptr->invalid_point_num = root->right_son_ptr->TreeSize;
            else
                root->right_son_ptr->invalid_point_num = root->right_son_ptr->down_del_num;
            root->right_son_ptr->need_push_down_to_left = true;
            root->right_son_ptr->need_push_down_to_right = true;
            root->need_push_down_to_right = false;
        }
        else
        {
            pthread_mutex_lock(&working_flag_mutex);
            root->right_son_ptr->tree_downsample_deleted |= root->tree_downsample_deleted;
            root->right_son_ptr->point_downsample_deleted |= root->tree_downsample_deleted;
            root->right_son_ptr->tree_deleted = root->tree_deleted || root->right_son_ptr->tree_downsample_deleted;
            root->right_son_ptr->point_deleted = root->right_son_ptr->tree_deleted || root->right_son_ptr->point_downsample_deleted;
            if (root->tree_downsample_deleted)
                root->right_son_ptr->down_del_num = root->right_son_ptr->TreeSize;
            if (root->tree_deleted)
                root->right_son_ptr->invalid_point_num = root->right_son_ptr->TreeSize;
            else
                root->right_son_ptr->invalid_point_num = root->right_son_ptr->down_del_num;
            root->right_son_ptr->need_push_down_to_left = true;
            root->right_son_ptr->need_push_down_to_right = true;
            if (rebuild_flag)
            {
                pthread_mutex_lock(&rebuild_logger_mutex_lock);
                record_rebuild_operation_locked(operation);
                pthread_mutex_unlock(&rebuild_logger_mutex_lock);
            }
            root->need_push_down_to_right = false;
            pthread_mutex_unlock(&working_flag_mutex);
        }
        pthread_mutex_unlock(&(root->right_son_ptr->push_down_mutex_lock));
    }
    return;
}

template <typename PointType>
void KD_TREE<PointType>::Update(KD_TREE_NODE *root)
{
    KD_TREE_NODE *left_son_ptr = root->left_son_ptr;
    KD_TREE_NODE *right_son_ptr = root->right_son_ptr;
    float tmp_range_x[2] = {INFINITY, -INFINITY};
    float tmp_range_y[2] = {INFINITY, -INFINITY};
    float tmp_range_z[2] = {INFINITY, -INFINITY};
    // Update Tree Size
    if (left_son_ptr != nullptr && right_son_ptr != nullptr)
    {
        root->TreeSize = left_son_ptr->TreeSize + right_son_ptr->TreeSize + 1;
        root->invalid_point_num = left_son_ptr->invalid_point_num + right_son_ptr->invalid_point_num + (root->point_deleted ? 1 : 0);
        root->down_del_num = left_son_ptr->down_del_num + right_son_ptr->down_del_num + (root->point_downsample_deleted ? 1 : 0);
        root->tree_downsample_deleted = left_son_ptr->tree_downsample_deleted & right_son_ptr->tree_downsample_deleted & root->point_downsample_deleted;
        root->tree_deleted = left_son_ptr->tree_deleted && right_son_ptr->tree_deleted && root->point_deleted;
        if (root->tree_deleted || (!left_son_ptr->tree_deleted && !right_son_ptr->tree_deleted && !root->point_deleted))
        {
            tmp_range_x[0] = min(min(left_son_ptr->node_range_x[0], right_son_ptr->node_range_x[0]), root->point.x);
            tmp_range_x[1] = max(max(left_son_ptr->node_range_x[1], right_son_ptr->node_range_x[1]), root->point.x);
            tmp_range_y[0] = min(min(left_son_ptr->node_range_y[0], right_son_ptr->node_range_y[0]), root->point.y);
            tmp_range_y[1] = max(max(left_son_ptr->node_range_y[1], right_son_ptr->node_range_y[1]), root->point.y);
            tmp_range_z[0] = min(min(left_son_ptr->node_range_z[0], right_son_ptr->node_range_z[0]), root->point.z);
            tmp_range_z[1] = max(max(left_son_ptr->node_range_z[1], right_son_ptr->node_range_z[1]), root->point.z);
        }
        else
        {
            if (!left_son_ptr->tree_deleted)
            {
                tmp_range_x[0] = min(tmp_range_x[0], left_son_ptr->node_range_x[0]);
                tmp_range_x[1] = max(tmp_range_x[1], left_son_ptr->node_range_x[1]);
                tmp_range_y[0] = min(tmp_range_y[0], left_son_ptr->node_range_y[0]);
                tmp_range_y[1] = max(tmp_range_y[1], left_son_ptr->node_range_y[1]);
                tmp_range_z[0] = min(tmp_range_z[0], left_son_ptr->node_range_z[0]);
                tmp_range_z[1] = max(tmp_range_z[1], left_son_ptr->node_range_z[1]);
            }
            if (!right_son_ptr->tree_deleted)
            {
                tmp_range_x[0] = min(tmp_range_x[0], right_son_ptr->node_range_x[0]);
                tmp_range_x[1] = max(tmp_range_x[1], right_son_ptr->node_range_x[1]);
                tmp_range_y[0] = min(tmp_range_y[0], right_son_ptr->node_range_y[0]);
                tmp_range_y[1] = max(tmp_range_y[1], right_son_ptr->node_range_y[1]);
                tmp_range_z[0] = min(tmp_range_z[0], right_son_ptr->node_range_z[0]);
                tmp_range_z[1] = max(tmp_range_z[1], right_son_ptr->node_range_z[1]);
            }
            if (!root->point_deleted)
            {
                tmp_range_x[0] = min(tmp_range_x[0], root->point.x);
                tmp_range_x[1] = max(tmp_range_x[1], root->point.x);
                tmp_range_y[0] = min(tmp_range_y[0], root->point.y);
                tmp_range_y[1] = max(tmp_range_y[1], root->point.y);
                tmp_range_z[0] = min(tmp_range_z[0], root->point.z);
                tmp_range_z[1] = max(tmp_range_z[1], root->point.z);
            }
        }
    }
    else if (left_son_ptr != nullptr)
    {
        root->TreeSize = left_son_ptr->TreeSize + 1;
        root->invalid_point_num = left_son_ptr->invalid_point_num + (root->point_deleted ? 1 : 0);
        root->down_del_num = left_son_ptr->down_del_num + (root->point_downsample_deleted ? 1 : 0);
        root->tree_downsample_deleted = left_son_ptr->tree_downsample_deleted & root->point_downsample_deleted;
        root->tree_deleted = left_son_ptr->tree_deleted && root->point_deleted;
        if (root->tree_deleted || (!left_son_ptr->tree_deleted && !root->point_deleted))
        {
            tmp_range_x[0] = min(left_son_ptr->node_range_x[0], root->point.x);
            tmp_range_x[1] = max(left_son_ptr->node_range_x[1], root->point.x);
            tmp_range_y[0] = min(left_son_ptr->node_range_y[0], root->point.y);
            tmp_range_y[1] = max(left_son_ptr->node_range_y[1], root->point.y);
            tmp_range_z[0] = min(left_son_ptr->node_range_z[0], root->point.z);
            tmp_range_z[1] = max(left_son_ptr->node_range_z[1], root->point.z);
        }
        else
        {
            if (!left_son_ptr->tree_deleted)
            {
                tmp_range_x[0] = min(tmp_range_x[0], left_son_ptr->node_range_x[0]);
                tmp_range_x[1] = max(tmp_range_x[1], left_son_ptr->node_range_x[1]);
                tmp_range_y[0] = min(tmp_range_y[0], left_son_ptr->node_range_y[0]);
                tmp_range_y[1] = max(tmp_range_y[1], left_son_ptr->node_range_y[1]);
                tmp_range_z[0] = min(tmp_range_z[0], left_son_ptr->node_range_z[0]);
                tmp_range_z[1] = max(tmp_range_z[1], left_son_ptr->node_range_z[1]);
            }
            if (!root->point_deleted)
            {
                tmp_range_x[0] = min(tmp_range_x[0], root->point.x);
                tmp_range_x[1] = max(tmp_range_x[1], root->point.x);
                tmp_range_y[0] = min(tmp_range_y[0], root->point.y);
                tmp_range_y[1] = max(tmp_range_y[1], root->point.y);
                tmp_range_z[0] = min(tmp_range_z[0], root->point.z);
                tmp_range_z[1] = max(tmp_range_z[1], root->point.z);
            }
        }
    }
    else if (right_son_ptr != nullptr)
    {
        root->TreeSize = right_son_ptr->TreeSize + 1;
        root->invalid_point_num = right_son_ptr->invalid_point_num + (root->point_deleted ? 1 : 0);
        root->down_del_num = right_son_ptr->down_del_num + (root->point_downsample_deleted ? 1 : 0);
        root->tree_downsample_deleted = right_son_ptr->tree_downsample_deleted & root->point_downsample_deleted;
        root->tree_deleted = right_son_ptr->tree_deleted && root->point_deleted;
        if (root->tree_deleted || (!right_son_ptr->tree_deleted && !root->point_deleted))
        {
            tmp_range_x[0] = min(right_son_ptr->node_range_x[0], root->point.x);
            tmp_range_x[1] = max(right_son_ptr->node_range_x[1], root->point.x);
            tmp_range_y[0] = min(right_son_ptr->node_range_y[0], root->point.y);
            tmp_range_y[1] = max(right_son_ptr->node_range_y[1], root->point.y);
            tmp_range_z[0] = min(right_son_ptr->node_range_z[0], root->point.z);
            tmp_range_z[1] = max(right_son_ptr->node_range_z[1], root->point.z);
        }
        else
        {
            if (!right_son_ptr->tree_deleted)
            {
                tmp_range_x[0] = min(tmp_range_x[0], right_son_ptr->node_range_x[0]);
                tmp_range_x[1] = max(tmp_range_x[1], right_son_ptr->node_range_x[1]);
                tmp_range_y[0] = min(tmp_range_y[0], right_son_ptr->node_range_y[0]);
                tmp_range_y[1] = max(tmp_range_y[1], right_son_ptr->node_range_y[1]);
                tmp_range_z[0] = min(tmp_range_z[0], right_son_ptr->node_range_z[0]);
                tmp_range_z[1] = max(tmp_range_z[1], right_son_ptr->node_range_z[1]);
            }
            if (!root->point_deleted)
            {
                tmp_range_x[0] = min(tmp_range_x[0], root->point.x);
                tmp_range_x[1] = max(tmp_range_x[1], root->point.x);
                tmp_range_y[0] = min(tmp_range_y[0], root->point.y);
                tmp_range_y[1] = max(tmp_range_y[1], root->point.y);
                tmp_range_z[0] = min(tmp_range_z[0], root->point.z);
                tmp_range_z[1] = max(tmp_range_z[1], root->point.z);
            }
        }
    }
    else
    {
        root->TreeSize = 1;
        root->invalid_point_num = (root->point_deleted ? 1 : 0);
        root->down_del_num = (root->point_downsample_deleted ? 1 : 0);
        root->tree_downsample_deleted = root->point_downsample_deleted;
        root->tree_deleted = root->point_deleted;
        tmp_range_x[0] = root->point.x;
        tmp_range_x[1] = root->point.x;
        tmp_range_y[0] = root->point.y;
        tmp_range_y[1] = root->point.y;
        tmp_range_z[0] = root->point.z;
        tmp_range_z[1] = root->point.z;
    }
    memcpy(root->node_range_x, tmp_range_x, sizeof(tmp_range_x));
    memcpy(root->node_range_y, tmp_range_y, sizeof(tmp_range_y));
    memcpy(root->node_range_z, tmp_range_z, sizeof(tmp_range_z));
    float x_L = (root->node_range_x[1] - root->node_range_x[0]) * 0.5;
    float y_L = (root->node_range_y[1] - root->node_range_y[0]) * 0.5;
    float z_L = (root->node_range_z[1] - root->node_range_z[0]) * 0.5;
    root->radius_sq = x_L*x_L + y_L * y_L + z_L * z_L;
    if (left_son_ptr != nullptr)
        left_son_ptr->father_ptr = root;
    if (right_son_ptr != nullptr)
        right_son_ptr->father_ptr = root;
    if (root == Root_Node && root->TreeSize > 3)
    {
        KD_TREE_NODE *son_ptr = root->left_son_ptr;
        if (son_ptr == nullptr)
            son_ptr = root->right_son_ptr;
        float tmp_bal = float(son_ptr->TreeSize) / (root->TreeSize - 1);
        root->alpha_del = float(root->invalid_point_num) / root->TreeSize;
        root->alpha_bal = (tmp_bal >= 0.5 - EPSS) ? tmp_bal : 1 - tmp_bal;
    }
    return;
}

// Copies one subtree into bounded scratch and records deleted values by mode.
template <typename PointType>
void KD_TREE<PointType>::flatten(KD_TREE_NODE *root, PointVector &Storage, delete_point_storage_set storage_type)
{
    if (root == nullptr)
        return;
    Push_Down(root);
    if (!root->point_deleted)
    {
        append_bounded_point(Storage, root->point);
    }
    flatten(root->left_son_ptr, Storage, storage_type);
    flatten(root->right_son_ptr, Storage, storage_type);
    switch (storage_type)
    {
    case NOT_RECORD:
        break;
    case DELETE_POINTS_REC:
        if (root->point_deleted && !root->point_downsample_deleted)
        {
            record_deleted_point(Points_deleted, root->point);
        }
        break;
    case MULTI_THREAD_REC:
        if (root->point_deleted && !root->point_downsample_deleted)
        {
            record_deleted_point(Multithread_Points_deleted, root->point);
        }
        break;
    default:
        break;
    }
    return;
}

// Recursively destroys one graph and releases its selected ownership counters.
template <typename PointType>
void KD_TREE<PointType>::delete_tree_nodes(KD_TREE_NODE **root, NodeOwnership ownership)
{
    if (*root == nullptr)
        return;
    Push_Down(*root);
    delete_tree_nodes(&(*root)->left_son_ptr, ownership);
    delete_tree_nodes(&(*root)->right_son_ptr, ownership);

    pthread_mutex_destroy(&(*root)->push_down_mutex_lock);
    destroy_tree_node(*root, ownership);
    *root = nullptr;

    return;
}

template <typename PointType>
bool KD_TREE<PointType>::same_point(PointType a, PointType b)
{
    return (fabs(a.x - b.x) < EPSS && fabs(a.y - b.y) < EPSS && fabs(a.z - b.z) < EPSS);
}

template <typename PointType>
float KD_TREE<PointType>::calc_dist(PointType a, PointType b)
{
    float dist = 0.0f;
    dist = (a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z);
    return dist;
}

template <typename PointType>
float KD_TREE<PointType>::calc_box_dist(KD_TREE_NODE *node, PointType point)
{
    if (node == nullptr)
        return INFINITY;
    float min_dist = 0.0;
    if (point.x < node->node_range_x[0])
        min_dist += (point.x - node->node_range_x[0]) * (point.x - node->node_range_x[0]);
    if (point.x > node->node_range_x[1])
        min_dist += (point.x - node->node_range_x[1]) * (point.x - node->node_range_x[1]);
    if (point.y < node->node_range_y[0])
        min_dist += (point.y - node->node_range_y[0]) * (point.y - node->node_range_y[0]);
    if (point.y > node->node_range_y[1])
        min_dist += (point.y - node->node_range_y[1]) * (point.y - node->node_range_y[1]);
    if (point.z < node->node_range_z[0])
        min_dist += (point.z - node->node_range_z[0]) * (point.z - node->node_range_z[0]);
    if (point.z > node->node_range_z[1])
        min_dist += (point.z - node->node_range_z[1]) * (point.z - node->node_range_z[1]);
    return min_dist;
}
template <typename PointType>
bool KD_TREE<PointType>::point_cmp_x(PointType a, PointType b) { return a.x < b.x; }
template <typename PointType>
bool KD_TREE<PointType>::point_cmp_y(PointType a, PointType b) { return a.y < b.y; }
template <typename PointType>
bool KD_TREE<PointType>::point_cmp_z(PointType a, PointType b) { return a.z < b.z; }

// Manual heap



// manual queue


// Manual Instatiations
template class KD_TREE<pcl::PointXYZ>;
template class KD_TREE<pcl::PointXYZI>;
template class KD_TREE<pcl::PointXYZINormal>;
