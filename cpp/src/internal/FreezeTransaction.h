#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include "ComposerAccess.h"
#include "FreezeAhead.h"
#include "SetlistAccess.h"

namespace tempo::detail {

inline std::uint64_t next_freeze_authoring_id() noexcept {
    static std::atomic<std::uint64_t> next{1};
    return next.fetch_add(1, std::memory_order_relaxed);
}

struct PreparedComposerParticipant {
    std::shared_ptr<ComposerAccess::AuthorState> owner;
    std::shared_ptr<const ComposerAccess::Definition> definition;
    std::uint64_t authoring_id = 0;
};

struct PreparedSetlistParticipant {
    std::shared_ptr<SetlistAccess::AuthorState> owner;
    std::shared_ptr<const SetlistAccess::Definition> definition;
    std::uint64_t authoring_id = 0;
};

struct PreparedCommitOrder {
    enum class Kind { Composer, Setlist };
    Kind kind = Kind::Composer;
    std::size_t index = 0;
    std::uint64_t authoring_id = 0;
};

class FreezeTransaction {
public:
    enum class Visit { Absent, Visiting, Prepared };

    std::shared_ptr<const ComposerAccess::Definition> prepare_composer(
            std::shared_ptr<ComposerAccess::AuthorState> owner) {
        freeze_ahead::reached(owner);
        if (owner->frozen) return owner->frozen;
        if (auto found = composer_indices_.find(owner.get()); found != composer_indices_.end()) {
            return composers_[found->second].definition;
        }
        freeze_ahead::preparing(owner);
        std::shared_ptr<const ComposerAccess::Definition> candidate;
        {
            const freeze_ahead::Freezing scope(owner.get());
            candidate = ComposerAccess::prepare(owner);
        }
        const std::size_t index = composers_.size();
        composer_indices_.emplace(owner.get(), index);
        composers_.push_back({std::move(owner), std::move(candidate), 0});
        composers_.back().authoring_id = composers_.back().owner->authoring_id;
        return composers_.back().definition;
    }

    Visit setlist_visit(const SetlistAccess::AuthorState* owner) const noexcept {
        const auto found = setlist_visits_.find(owner);
        return found == setlist_visits_.end() ? Visit::Absent : found->second;
    }

    void begin_setlist(const SetlistAccess::AuthorState* owner) {
        setlist_visits_[owner] = Visit::Visiting;
    }

    void add_setlist(std::shared_ptr<SetlistAccess::AuthorState> owner,
                     std::shared_ptr<const SetlistAccess::Definition> definition) {
        const std::size_t index = setlists_.size();
        setlist_indices_.emplace(owner.get(), index);
        setlists_.push_back(
            {std::move(owner), std::move(definition), 0});
        setlists_.back().authoring_id = setlists_.back().owner->authoring_id;
        setlist_visits_[setlists_.back().owner.get()] = Visit::Prepared;
    }

    std::shared_ptr<const SetlistAccess::Definition> prepared_setlist(
            const SetlistAccess::AuthorState* owner) const {
        const auto found = setlist_indices_.find(owner);
        if (found == setlist_indices_.end()) {
            throw std::logic_error("Setlist transaction participant is not prepared");
        }
        return setlists_[found->second].definition;
    }

    void seal() {
        if (sealed_) throw std::logic_error("freeze transaction is already sealed");
        commit_order_.reserve(composers_.size() + setlists_.size());
        for (std::size_t i = 0; i < composers_.size(); ++i) {
            commit_order_.push_back(
                {PreparedCommitOrder::Kind::Composer, i, composers_[i].authoring_id});
        }
        for (std::size_t i = 0; i < setlists_.size(); ++i) {
            commit_order_.push_back(
                {PreparedCommitOrder::Kind::Setlist, i, setlists_[i].authoring_id});
        }
        std::sort(commit_order_.begin(), commit_order_.end(),
                  [](const PreparedCommitOrder& left, const PreparedCommitOrder& right) {
                      return left.authoring_id < right.authoring_id;
                  });
        if (freeze_ahead::in_step()) {
            std::vector<std::shared_ptr<SetlistAccess::AuthorState>> setlists;
            std::vector<std::shared_ptr<ComposerAccess::AuthorState>> composers;
            for (const auto& participant : setlists_) setlists.push_back(participant.owner);
            for (const auto& participant : composers_) composers.push_back(participant.owner);
            freeze_ahead::committing(setlists, composers);
        } else {
            uses_.publish();
        }
        sealed_ = true;
    }

    void commit() noexcept {
        for (const PreparedCommitOrder& item : commit_order_) {
            if (item.kind == PreparedCommitOrder::Kind::Composer) {
                PreparedComposerParticipant& participant = composers_[item.index];
                participant.owner->frozen = std::move(participant.definition);
            } else {
                PreparedSetlistParticipant& participant = setlists_[item.index];
                participant.owner->frozen = std::move(participant.definition);
            }
        }
    }

private:
    std::vector<PreparedComposerParticipant> composers_;
    std::vector<PreparedSetlistParticipant> setlists_;
    std::vector<PreparedCommitOrder> commit_order_;
    std::unordered_map<const ComposerAccess::AuthorState*, std::size_t> composer_indices_;
    std::unordered_map<const SetlistAccess::AuthorState*, std::size_t> setlist_indices_;
    std::unordered_map<const SetlistAccess::AuthorState*, Visit> setlist_visits_;
    bool sealed_ = false;
    freeze_ahead::Uses uses_;
};

static_assert(noexcept(std::declval<FreezeTransaction&>().commit()));
static_assert(std::is_nothrow_move_assignable_v<
              std::shared_ptr<const ComposerAccess::Definition>>);
static_assert(std::is_nothrow_move_assignable_v<
              std::shared_ptr<const SetlistAccess::Definition>>);

}  // namespace tempo::detail
