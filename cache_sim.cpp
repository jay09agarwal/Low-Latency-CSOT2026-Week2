#include "cache_sim.hpp"
#include <vector>
#include <cstdint>

namespace
{
    static constexpr std::size_t L1_SETS = 64;
    static constexpr std::size_t WAYS = 8;
    static constexpr std::size_t L2_SETS = 512;

    struct CacheLevel
    {
        std::vector<uint64_t> tags;
        std::vector<bool> valid;
        std::vector<bool> dirty;
        std::vector<uint8_t> position;
        std::size_t SETS;

        void init(std::size_t sets)
        {
            SETS = sets;
            tags.assign(sets * WAYS, 0);
            valid.assign(sets * WAYS, 0);
            dirty.assign(sets * WAYS, 0);
            position.assign(sets * WAYS, 0);

            for (std::size_t s = 0; s < sets; ++s)
            {
                for (std::size_t w = 0; w < 8; ++w)
                {
                    position[s * 8 + w] = w;
                }
            }
        }

        void make_mru(std::size_t set_idx, std::size_t hit_way)
        {
            std::size_t base = set_idx * 8;
            uint8_t prev_pos = position[base + hit_way];
            for (std::size_t w = 0; w < 8; ++w)
            {
                if (position[base + w] < prev_pos)
                {
                    position[base + w]++;
                }
            }
            position[base + hit_way] = 0;
        }

        std::size_t get_alloc_way(std::size_t set_idx) const
        {
            std::size_t base = set_idx * 8;

            for (std::size_t w = 0; w < 8; ++w)
            {
                if (!valid[base + w])
                {
                    return w;
                }
            }

            for (std::size_t w = 0; w < 8; ++w)
            {
                if (position[base + w] == 7)
                {
                    return w;
                }
            }
            return 0;
        }
    };
}

class CacheSimul final : public csot::CacheSim
{
private:
    CacheLevel l1;
    CacheLevel l2;

public:
    void on_init() override
    {
        l1.init(L1_SETS);
        l2.init(L2_SETS);
    }

    csot::CacheStats run(const csot::MemAccess *acc, std::size_t n) override
    {
        csot::CacheStats st{};
        for (std::size_t i = 0; i < n; ++i)
        {
            uint64_t b = (acc[i].address >> 6);
            bool is_write = (acc[i].is_write == 1);
            if (is_write)
            {
                st.writes++;
            }
            else
            {
                st.reads++;
            }

            std::size_t s1 = b & 63;
            uint64_t t1 = (b >> 6);

            std::size_t s2 = b & 511;
            uint64_t t2 = (b >> 9);

            std::size_t base1 = s1 * 8;
            bool l1_hit = 0;
            for (std::size_t w = 0; w < 8; ++w)
            {
                if (l1.valid[base1 + w] and l1.tags[base1 + w] == t1)
                {
                    st.l1_hits++;
                    l1.make_mru(s1, w);
                    if (is_write)
                    {
                        l1.dirty[base1 + w] = 1;
                    }
                    l1_hit = 1;
                    break;
                }
            }

            if (l1_hit)
            {
                continue;
            }

            st.l1_misses++;

            std::size_t base2 = s2 * 8;
            bool l2_hit = 0;
            for (std::size_t w = 0; w < 8; ++w)
            {
                if (l2.valid[base2 + w] and l2.tags[base2 + w] == t2)
                {
                    st.l2_hits++;
                    l2.make_mru(s2, w);
                    l2_hit = 1;
                    break;
                }
            }

            if (!l2_hit)
            {
                st.l2_misses++;

                std::size_t alloc_way2 = l2.get_alloc_way(s2);
                if (l2.valid[base2 + alloc_way2] and l2.dirty[base2 + alloc_way2])
                {
                    st.dirty_writebacks++;
                }

                l2.tags[base2 + alloc_way2] = t2;
                l2.valid[base2 + alloc_way2] = 1;
                l2.dirty[base2 + alloc_way2] = 0;
                l2.make_mru(s2, alloc_way2);
            }

            std::size_t alloc_way1 = l1.get_alloc_way(s1);
            if (l1.valid[base1 + alloc_way1] and l1.dirty[base1 + alloc_way1])
            {
                uint64_t complete_address = (l1.tags[base1 + alloc_way1] << 6) | s1;
                std::size_t new_s2 = (complete_address & 511);
                uint64_t new_t2 = (complete_address >> 9);
                std::size_t new_base = new_s2 * 8;

                bool l2_writeback_hit = 0;
                for (std::size_t w = 0; w < 8; w++)
                {
                    if (l2.valid[new_base + w] and l2.tags[new_base + w] == new_t2)
                    {
                        l2.dirty[new_base + w] = 1;
                        l2_writeback_hit = 1;
                        break;
                    }
                }

                if (!l2_writeback_hit)
                {
                    std::size_t new_alloc_way2 = l2.get_alloc_way(new_s2);
                    if (l2.valid[new_base + new_alloc_way2] and l2.dirty[new_base + new_alloc_way2])
                    {
                        st.dirty_writebacks++;
                    }

                    l2.tags[new_base + new_alloc_way2] = new_t2;
                    l2.valid[new_base + new_alloc_way2] = 1;
                    l2.dirty[new_base + new_alloc_way2] = 1;
                    l2.make_mru(new_s2, new_alloc_way2);
                }
            }

            l1.tags[base1 + alloc_way1] = t1;
            l1.valid[base1 + alloc_way1] = 1;
            l1.dirty[base1 + alloc_way1] = is_write;
            l1.make_mru(s1, alloc_way1);
        }

        return st;
    }
};

extern "C" csot::CacheSim *create_cache_sim()
{
    return new CacheSimul();
}