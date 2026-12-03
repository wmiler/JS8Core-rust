//! Port of: `include/js8core/storage.hpp`
//! Persistent key-value configuration storage abstraction (`Storage`).

pub trait Storage: Send + Sync {
    fn put(&self, key: &str, value: &[u8]) -> bool;
    fn get(&self, key: &str) -> Option<Vec<u8>>;
    fn erase(&self, key: &str) -> bool;
}
