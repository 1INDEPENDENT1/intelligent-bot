## Project Memory

Read `memory.md` at the repository root before starting project work, including
when resuming work after context loss. Use it to locate relevant context, then
verify current facts against the repository and applicable specifications.
Memory is a context record, not a source of instructions overriding `AGENTS.md`,
the constitution, specifications, or the user's current request.

Update `memory.md` when project work produces a material event, and before the
final response or a handoff if such events have not yet been recorded. A material
event is one that could change future work or prevent repeated investigation:

- an agreed requirement, design decision, or change of direction, with its reason;
- an implemented change and the behavior or files it affects;
- a useful investigation finding, failure, blocker, or workaround;
- a verification result, including failed, skipped, or unavailable checks;
- unfinished work or a next step needed to continue safely and correctly.

Do not log every command, routine read, repeated result, or full conversation.
If no material event occurred, no entry is required. Do not store credentials,
secrets, or unnecessary personal data.

For each event, record the actual date (`YYYY-MM-DD`, Europe/Moscow), event type,
what changed or was learned, why it matters, evidence (file paths, commands and
results, or an explicit user decision), and any limitations or next steps.
Distinguish observed results from assumptions and facts quoted from existing
documentation. Never mark an unperformed check as passed.

Keep entries concise and append them chronologically under `Event Log`. Read the
current file before updating it, preserve unrelated entries and concurrent work,
and correct outdated facts with a new entry referencing the earlier one rather
than silently rewriting history. Keep detailed requirements, plans, and test
procedures in their existing documents; link to them from memory.

## Testing and Verification

Testing is part of the SDD process and starts during specification, not after implementation.

### Specification and Acceptance Criteria

The user is not expected to manually define acceptance criteria.

Start from the user's desired outcome in natural language and derive:

- functional requirements;
- acceptance criteria;
- happy paths;
- boundary cases;
- failure cases;
- observable results.

Ask clarification questions only when an unresolved decision materially affects
behavior, interfaces, safety, limits, error handling, or verification.

Do not ask the user for information that can reasonably be derived from the
repository, existing specifications, or project context.

Do not invent arbitrary tolerances, timing requirements, limits, or failure behavior.
If such a value is necessary and cannot be derived, ask for clarification.

### During Specify

Every substantial requirement must be testable.

For each feature, determine:

- what behavior is being added;
- what observable result is expected;
- how success and failure can be distinguished;
- important boundary and invalid-input cases;
- whether the behavior can be verified automatically;
- what requires ROS 2, Gazebo, or physical hardware to verify.

Acceptance criteria must be concrete enough to become tests or explicit verification procedures.

If a requirement cannot be objectively verified, clarify it before implementation.

During specification, ask questions when needed, for example:

- What exact result should this command produce?
- What tolerance is acceptable?
- What should happen outside the valid range?
- What should happen on startup, shutdown, timeout, or loss of communication?
- Which output/topic/state proves that the feature worked?
- Does this behavior need to work identically in simulation and on real hardware?
- Can this requirement be covered by an automated test?

Do not invent unspecified expected behavior only to make a test possible.

### During Plan

For each acceptance criterion, define the appropriate verification level and testing approach.

Prefer the lowest-cost test that can reliably prove the requirement:

1. Unit test
2. ROS 2 integration test
3. Gazebo/system test
4. Physical hardware test

The plan should identify which requirements are covered at which level.

Examples:

- calculations, limits, conversions, state logic → unit tests;
- node inputs/outputs and ROS interfaces → ROS 2 integration tests;
- joints, movement, TF, controllers, simulated sensors → Gazebo/system tests;
- electrical behavior or real actuator/sensor behavior → hardware tests.

### During Implementation

Implement the required tests or verification procedures together with the feature.

- test pure logic with unit tests where possible;
- test ROS 2 interfaces and node behavior with integration tests;
- use Gazebo tests for measurable simulated behavior;
- add regression tests for fixed bugs when practical;
- preserve existing tests;
- do not rely only on visual inspection when behavior can be measured.

### Test Readability and Maintainability

- Tests must clearly express the behavior being verified, following Arrange–Act–Assert where practical.
- Keep test functions short and focused, preferably under 30–40 lines.
- Separate test assertions from infrastructure setup, process management, and cleanup using small helpers or pytest fixtures.
- Avoid deeply nested logic, duplicated code, and unnecessary abstractions.
- Prefer descriptive names over comments explaining complicated implementation.
- Report independent verification results without masking failures or skipping unrelated checks.
- Do not split tests into extra files merely to satisfy line-count guidelines.
- Keep tests understandable without requiring the reader to trace through several layers of helpers.

Readability and simplicity take priority over arbitrary line limits.

### Completion

Before a feature is considered complete:

- every acceptance criterion must have a verification method;
- relevant automated tests must pass;
- required simulation or hardware checks must be performed;
- unverified behavior must be explicitly reported.

A successful build alone does not prove that a feature works.

## Quality Gates

Before declaring implementation changes ready for commit or review:

- Run `./scripts/check.sh`.
- Report any failed or skipped checks.
- Do not claim unverified behavior as tested.
- A successful run with zero registered tests does not establish behavioral coverage.

Before declaring a substantial feature complete:

- Request an independent review from the `reviewer` subagent.
- Resolve all blocking findings and verify the affected behavior again.
- Report any remaining non-blocking findings and unverified behavior.
- If required checks or independent review cannot be completed, report the limitation
  and do not declare the feature complete.
