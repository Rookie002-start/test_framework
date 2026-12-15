#pragma once

namespace robot::communication {

// Admission to local transport storage. Completion is reported separately.
enum class SubmitResult { accepted, busy, invalid, unavailable };

} // namespace robot::communication
