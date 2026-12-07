#ifndef BOUNDED_TLS_WRITE_H
#define BOUNDED_TLS_WRITE_H

class ScopedBoundedTlsWrite {
public:
    ScopedBoundedTlsWrite() noexcept;
    ~ScopedBoundedTlsWrite();

    ScopedBoundedTlsWrite(const ScopedBoundedTlsWrite&) = delete;
    ScopedBoundedTlsWrite& operator=(const ScopedBoundedTlsWrite&) = delete;

private:
    bool previously_enabled_;
};

#endif
