/**
 * @file uorb_safety_test.cpp
 * @brief Allocation, callback-handle and registry-capacity tests for uORB.
 */

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <mutex>
#include <new>
#include <thread>

#if defined(_WIN32)
#include <malloc.h>
#endif

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/uorb/TopicRegistry.hpp"

namespace {

std::atomic<bool> g_track_allocations{false};
std::atomic<std::size_t> g_allocation_count{0U};

void count_allocation() noexcept
{
    if (g_track_allocations.load(std::memory_order_relaxed)) {
        g_allocation_count.fetch_add(1U, std::memory_order_relaxed);
    }
}

[[nodiscard]] void* allocate(const std::size_t size)
{
    count_allocation();
    void* const memory = std::malloc(size == 0U ? 1U : size);
    if (memory == nullptr) {
        std::abort(); // The project is built with exceptions disabled.
    }
    return memory;
}

[[nodiscard]] void* allocate_nothrow(const std::size_t size) noexcept
{
    count_allocation();
    return std::malloc(size == 0U ? 1U : size);
}

[[nodiscard]] void* allocate_aligned(const std::size_t size, const std::size_t alignment)
{
    count_allocation();
#if defined(_WIN32)
    void* const memory = _aligned_malloc(size == 0U ? 1U : size, alignment);
    if (memory == nullptr) {
        std::abort();
    }
    return memory;
#else
    void* memory = nullptr;
    if (posix_memalign(&memory, alignment, size == 0U ? 1U : size) != 0) {
        std::abort();
    }
    return memory;
#endif
}

[[nodiscard]] void* allocate_aligned_nothrow(
    const std::size_t size, const std::size_t alignment) noexcept
{
    count_allocation();
#if defined(_WIN32)
    return _aligned_malloc(size == 0U ? 1U : size, alignment);
#else
    void* memory = nullptr;
    if (posix_memalign(&memory, alignment, size == 0U ? 1U : size) != 0) {
        return nullptr;
    }
    return memory;
#endif
}

void deallocate_aligned(void* const memory) noexcept
{
#if defined(_WIN32)
    _aligned_free(memory);
#else
    std::free(memory);
#endif
}

class CountingMutex final : public shahbaz::platform::Mutex {
public:
    void lock() noexcept override
    {
        lock_attempts.fetch_add(1U, std::memory_order_release);
        mutex.lock();
    }

    void unlock() noexcept override { mutex.unlock(); }

    std::atomic<std::uint32_t> lock_attempts{0U};

private:
    std::mutex mutex;
};

struct CallbackGate final {
    std::atomic<bool> entered{false};
    std::atomic<bool> release{false};
};

void blocking_callback(void* const context) noexcept
{
    auto* const gate = static_cast<CallbackGate*>(context);
    gate->entered.store(true, std::memory_order_release);
    while (!gate->release.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }
}

} // namespace

// Replaceable allocation functions let this test count C++ heap use in the
// steady-state publish/subscribe path. The tested implementation must use
// fixed storage after its topics, registry, subscriptions and callbacks exist.
void* operator new(const std::size_t size) { return allocate(size); }
void* operator new[](const std::size_t size) { return allocate(size); }
void* operator new(const std::size_t size, const std::nothrow_t&) noexcept
{
    return allocate_nothrow(size);
}
void* operator new[](const std::size_t size, const std::nothrow_t&) noexcept
{
    return allocate_nothrow(size);
}
void operator delete(void* const memory) noexcept { std::free(memory); }
void operator delete[](void* const memory) noexcept { std::free(memory); }
void operator delete(void* const memory, const std::size_t) noexcept { std::free(memory); }
void operator delete[](void* const memory, const std::size_t) noexcept { std::free(memory); }
void operator delete(void* const memory, const std::nothrow_t&) noexcept { std::free(memory); }
void operator delete[](void* const memory, const std::nothrow_t&) noexcept { std::free(memory); }

void* operator new(const std::size_t size, const std::align_val_t alignment)
{
    return allocate_aligned(size, static_cast<std::size_t>(alignment));
}
void* operator new[](const std::size_t size, const std::align_val_t alignment)
{
    return allocate_aligned(size, static_cast<std::size_t>(alignment));
}
void* operator new(
    const std::size_t size, const std::align_val_t alignment, const std::nothrow_t&) noexcept
{
    return allocate_aligned_nothrow(size, static_cast<std::size_t>(alignment));
}
void* operator new[](
    const std::size_t size, const std::align_val_t alignment, const std::nothrow_t&) noexcept
{
    return allocate_aligned_nothrow(size, static_cast<std::size_t>(alignment));
}
void operator delete(void* const memory, const std::align_val_t) noexcept { deallocate_aligned(memory); }
void operator delete[](void* const memory, const std::align_val_t) noexcept { deallocate_aligned(memory); }
void operator delete(
    void* const memory, const std::align_val_t, const std::nothrow_t&) noexcept
{
    deallocate_aligned(memory);
}
void operator delete[](
    void* const memory, const std::align_val_t, const std::nothrow_t&) noexcept
{
    deallocate_aligned(memory);
}
void operator delete(void* const memory, const std::size_t, const std::align_val_t) noexcept
{
    deallocate_aligned(memory);
}
void operator delete[](void* const memory, const std::size_t, const std::align_val_t) noexcept
{
    deallocate_aligned(memory);
}

TEST(UorbMemory, OperationsDoNotAllocateAfterInitialization)
{
    using namespace shahbaz::middleware::uorb;
    using shahbaz::msg::ParameterUpdate;
    using shahbaz::msg::TopicId;

    shahbaz::test::HostMutex registry_mutex;
    shahbaz::test::HostMutex data_mutex;
    shahbaz::test::HostMutex callback_mutex;
    Topic<ParameterUpdate> topic{TopicId::ParameterUpdate, data_mutex, callback_mutex};
    TopicRegistry<1U> registry{registry_mutex};
    Subscription<ParameterUpdate> subscription{topic};

    std::uint32_t callback_count = 0U;
    CallbackHandle callback_handle{};
    const TopicCallback callback = [](void* context) noexcept {
        ++(*static_cast<std::uint32_t*>(context));
    };

    ASSERT_EQ(registry.register_topic(topic), TopicStatus::Ok);
    ASSERT_EQ(topic.subscribe(callback, &callback_count, callback_handle), TopicStatus::Ok);

    // Initialize the injected host mutexes before measuring steady-state work.
    ParameterUpdate warmup{};
    warmup.valid = true;
    (void)topic.publish(warmup);
    ParameterUpdate received{};
    ASSERT_TRUE(subscription.update(received));
    ASSERT_EQ(registry.find<ParameterUpdate>(TopicId::ParameterUpdate), &topic);
    ASSERT_EQ((registry.find<ParameterUpdate, 1U>(TopicId::ParameterUpdate)), nullptr);
    callback_count = 0U;

    constexpr std::uint32_t kIterations = 1024U;
    g_allocation_count.store(0U, std::memory_order_relaxed);
    g_track_allocations.store(true, std::memory_order_release);

    bool operations_ok = true;
    for (std::uint32_t sequence = 1U; sequence <= kIterations; ++sequence) {
        ParameterUpdate message{};
        message.timestamp = sequence;
        message.timestamp_sample = sequence;
        message.generation = sequence;
        message.valid = true;

        const std::uint64_t publication_generation = topic.publish(message);
        ParameterUpdate copy{};
        const bool copied = subscription.update(copy);
        const auto* const found = registry.find<ParameterUpdate>(TopicId::ParameterUpdate);

        if (publication_generation != static_cast<std::uint64_t>(sequence) + 1U ||
            !copied || copy.generation != sequence || found != &topic) {
            operations_ok = false;
        }
    }

    g_track_allocations.store(false, std::memory_order_release);
    const std::size_t allocations = g_allocation_count.load(std::memory_order_relaxed);
    const std::uint32_t callbacks = callback_count;

    EXPECT_TRUE(operations_ok);
    EXPECT_EQ(callbacks, kIterations);
    EXPECT_EQ(allocations, 0U);
    EXPECT_EQ(topic.unsubscribe(callback_handle), TopicStatus::Ok);
}

TEST(UorbCallback, RejectsInvalidDuplicateFullAndStaleHandles)
{
    using namespace shahbaz::middleware::uorb;
    using shahbaz::msg::ParameterUpdate;
    using shahbaz::msg::TopicId;

    shahbaz::test::HostMutex data_mutex;
    shahbaz::test::HostMutex callback_mutex;
    Topic<ParameterUpdate, 1U> topic{TopicId::ParameterUpdate, data_mutex, callback_mutex};

    std::uint32_t first_calls = 0U;
    std::uint32_t second_calls = 0U;
    const TopicCallback callback = [](void* context) noexcept {
        ++(*static_cast<std::uint32_t*>(context));
    };

    CallbackHandle first_handle{};
    CallbackHandle duplicate_handle{};
    CallbackHandle second_handle{};
    EXPECT_EQ(topic.subscribe(nullptr, &first_calls, first_handle), TopicStatus::InvalidArgument);
    EXPECT_EQ(topic.subscribe(callback, &first_calls, first_handle), TopicStatus::Ok);
    EXPECT_EQ(topic.subscribe(callback, &first_calls, duplicate_handle), TopicStatus::AlreadyRegistered);
    EXPECT_FALSE(duplicate_handle.valid());
    EXPECT_EQ(topic.subscribe(callback, &second_calls, second_handle), TopicStatus::Full);
    EXPECT_FALSE(second_handle.valid());

    ParameterUpdate message{};
    (void)topic.publish(message);
    EXPECT_EQ(first_calls, 1U);
    EXPECT_EQ(topic.unsubscribe(first_handle), TopicStatus::Ok);

    EXPECT_EQ(topic.subscribe(callback, &second_calls, second_handle), TopicStatus::Ok);
    EXPECT_EQ(second_handle.slot, first_handle.slot);
    EXPECT_NE(second_handle.generation, first_handle.generation);
    EXPECT_EQ(topic.unsubscribe(first_handle), TopicStatus::CallbackNotFound);

    (void)topic.publish(message);
    EXPECT_EQ(first_calls, 1U);
    EXPECT_EQ(second_calls, 1U);
    EXPECT_EQ(topic.unsubscribe(second_handle), TopicStatus::Ok);
    EXPECT_EQ(topic.unsubscribe(CallbackHandle{}), TopicStatus::InvalidArgument);
}

TEST(UorbCallback, UnsubscribeWaitsForInFlightDispatch)
{
    using namespace shahbaz::middleware::uorb;
    using shahbaz::msg::ParameterUpdate;
    using shahbaz::msg::TopicId;

    shahbaz::test::HostMutex data_mutex;
    CountingMutex callback_mutex;
    Topic<ParameterUpdate> topic{TopicId::ParameterUpdate, data_mutex, callback_mutex};
    CallbackGate gate;
    CallbackHandle handle{};

    ASSERT_EQ(topic.subscribe(&blocking_callback, &gate, handle), TopicStatus::Ok);
    ASSERT_EQ(callback_mutex.lock_attempts.load(std::memory_order_acquire), 1U);

    ParameterUpdate message{};
    std::thread publisher([&topic, &message] { (void)topic.publish(message); });
    while (!gate.entered.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }

    TopicStatus unsubscribe_status = TopicStatus::InvalidArgument;
    std::atomic<bool> unsubscribe_finished{false};
    std::thread unsubscriber([&] {
        unsubscribe_status = topic.unsubscribe(handle);
        unsubscribe_finished.store(true, std::memory_order_release);
    });

    // subscribe() took lock once, publish() is holding it, and this third
    // attempt is the unsubscriber blocked behind the in-flight callback.
    while (callback_mutex.lock_attempts.load(std::memory_order_acquire) < 3U) {
        std::this_thread::yield();
    }
    const bool unsubscribe_returned_while_callback_was_active =
        unsubscribe_finished.load(std::memory_order_acquire);

    gate.release.store(true, std::memory_order_release);
    publisher.join();
    unsubscriber.join();

    EXPECT_FALSE(unsubscribe_returned_while_callback_was_active);
    EXPECT_EQ(unsubscribe_status, TopicStatus::Ok);
    EXPECT_TRUE(unsubscribe_finished.load(std::memory_order_acquire));
}

TEST(UorbRegistry, RejectsDuplicateIdsAndReportsCapacityExhaustion)
{
    using namespace shahbaz::middleware::uorb;
    using shahbaz::msg::ParameterUpdate;
    using shahbaz::msg::TopicId;
    using shahbaz::msg::VehicleStatus;

    shahbaz::test::HostMutex registry_mutex;
    shahbaz::test::HostMutex first_data_mutex;
    shahbaz::test::HostMutex first_callback_mutex;
    shahbaz::test::HostMutex duplicate_data_mutex;
    shahbaz::test::HostMutex duplicate_callback_mutex;
    shahbaz::test::HostMutex other_data_mutex;
    shahbaz::test::HostMutex other_callback_mutex;

    Topic<ParameterUpdate> first{TopicId::ParameterUpdate, first_data_mutex, first_callback_mutex};
    Topic<VehicleStatus> duplicate_id{TopicId::ParameterUpdate, duplicate_data_mutex, duplicate_callback_mutex};
    Topic<VehicleStatus> other{TopicId::VehicleStatus, other_data_mutex, other_callback_mutex};
    TopicRegistry<1U> registry{registry_mutex};

    EXPECT_EQ(registry.register_topic(first), TopicStatus::Ok);
    EXPECT_EQ(registry.register_topic(duplicate_id), TopicStatus::AlreadyRegistered);
    EXPECT_EQ(registry.register_topic(other), TopicStatus::Full);
    EXPECT_EQ(registry.size(), 1U);
    EXPECT_EQ(registry.find<ParameterUpdate>(TopicId::ParameterUpdate), &first);
    EXPECT_EQ(registry.find<VehicleStatus>(TopicId::ParameterUpdate), nullptr);
}
