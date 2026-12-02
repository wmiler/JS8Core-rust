• Redesign, don't line-by-line translate: Map C++ inheritance/RTTI to Rust enums or traits, raw pointers/RAII to ownership/borrowing, and preprocessor macros to const, generics, or cfg flags.
• Minimize unsafe: Keep idiomatic, safe Rust abstractions.
• Verify continuously: Run cargo test after every module conversion
