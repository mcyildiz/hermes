#pragma once

// Lending a container to readers on other threads without copying it.
//
// The Design's arrays are plain members that its one writer edits in place.
// To give a snapshot the same data without a copy, the Design *lends* a
// container: the snapshot keeps raw pointers into it plus a share of the Loan.
// From then on nobody may write that memory. Before its next edit the owner
// calls own(), which gives the lent memory to the Loan (moving a vector keeps
// its address, so the readers' pointers stay good) and goes on with a private
// copy. The memory is freed when the last reader lets go.
//
// Reading the container costs nothing extra on either side; an edit costs one
// null check, and a copy the first time after lending.

#include <memory>
#include <utility>

namespace hermes::detail {

/// `Obj`: a container whose move keeps the addresses of its elements
/// (std::vector, or a class made of vectors).
template <class Obj>
class Lender {
 public:
  Lender() = default;
  Lender(Lender&&) noexcept = default;
  Lender& operator=(Lender&&) noexcept = default;

  bool lent() const { return loan_ != nullptr; }
  /// Keeps the container's memory alive and unchanged for as long as it is held.
  std::shared_ptr<const void> lend() {
    if (!loan_) loan_ = std::make_shared<Loan>();
    return loan_;
  }
  /// Call before any edit of `obj`: afterwards no reader sees its memory.
  /// Moves `obj` to new memory if it was lent.
  void own(Obj& obj) {
    if (!loan_) return;
    Obj copy(obj);
    release(obj);
    obj = std::move(copy);
  }
  /// Call before destroying or replacing `obj`: hands lent memory to the
  /// readers, without a copy. `obj` is left moved-from if it was lent.
  void release(Obj& obj) noexcept {
    if (!loan_) return;
    loan_->kept = std::move(obj);
    loan_.reset();
  }

 private:
  struct Loan {
    Obj kept;  ///< Written once by the owner, never read by readers.
  };
  std::shared_ptr<Loan> loan_;
};

}  // namespace hermes::detail
