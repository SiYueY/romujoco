# C++20 implementation and maintenance contract

RoMuJoCo is a Linux x86_64 C++20 SDK over the pinned native engine.
Preserve public signatures, layouts, native data access and exact symbol lists.
Public headers contain declarations and necessary small inline accessors,
templates or value types; ordinary initialization and resource management are
out of line. Keep cold constructors hidden. ModelInfo friendship is allowed
for controlled construction and private binding identity, not arbitrary
container access. Public inline definitions must not depend on NDEBUG.
Invalid single-resource IDs or foreign Data are fail-fast preconditions;
group operations retain checked false/no-write behavior. Do not use an
exception, sentinel span or copy to hide a violated precondition.

Use snake_case functions/variables, PascalCase types, explicit braces,
direct includes and existing clang-format (two-space indent). Prefer const
references for read-only operations; native pointer constness is shallow.
Use non-owning pointers/views only with a stated lifetime and synchronization
contract. Unique cleanup/restoration guards are not copyable; move only when
ownership transfer is meaningful. No implicit forward, step or allocation in
resource hot paths. Preserve the existing setup exception / factory diagnostic /
recoverable bool / status-enum error taxonomy. Document preconditions; do not
blanket add noexcept to functions that can allocate, lock or call callbacks.
Keep third-party code unchanged, with explicit ownership and failure boundaries.
Native GLFW and process-global timer lifecycle require all MuJoCo workers to
quiesce at startup and teardown, even for independent Model/Data pairs.
Internal decomposition must be cohesive and evidence-driven; no speculative
managers, type erasure or additional public layers.

Run strict owned-code lint and formatting, mixed-configuration consumers,
Debug/Release regression and symbol/layout checks. Keep explicit test-only
dependency versions and retain diagnostics. Do not waive a failed browser
test because a different test has an environment failure.
