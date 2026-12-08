#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstring>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "shape.hpp"

#define XXH_INLINE_ALL
#include "xxhash.h"
#undef XXH_INLINE_ALL

class TriShapeVertexData;
class F4EEFixedString;

struct MorphToApply {
	std::shared_ptr<TriShapeVertexData> morph;
	std::shared_ptr<F4EEFixedString> name;
	float factor;
};

class MorphResultCache {
public:
	void SetCacheLimit(std::size_t bytes) {
		maxCacheBytes = bytes;
	}

	template<typename ApplyMorphsFn>
	void ApplyMorphs(Morpher::Vector3* output, std::size_t count, const std::vector<MorphToApply>& inputs, ApplyMorphsFn applyMorphs) {
		if (count == 0 || maxCacheBytes == 0) {
			applyMorphs();
			return;
		}

		const auto stage = static_cast<char>(Stage::Morph);
		const KeyParts key{ {{
			{&stage, sizeof(stage)},
			{&count, sizeof(count)},
			{output, count * sizeof(*output)},
		}}, &inputs };
		const auto hash = HashKey(key);

		const auto found = FindEntry(hash, key, count);
		if (found && MatchesMorphReferences(found->morphReferences, inputs)) {
			std::copy(found->result.begin(), found->result.end(), output);
			return;
		}

		// applyMorphs overwrites the original positions referenced by key.
		auto keyBytes = AssembleKey(key);
		if (applyMorphs()) {
			StoreResult(hash, std::move(keyBytes), output, count, CollectMorphReferences(inputs));
		}
	}


	template<typename RecalculateFrameFn>
	void ApplyNormalsAndTangents(const Morpher::Vector3* positions, const Morpher::Vector3* uvs, std::size_t vertexCount, const Morpher::Triangle* triangles, std::size_t triangleCount, Morpher::Vector3* output, RecalculateFrameFn recalculateFrame) {
		constexpr std::size_t kFrameVectorsPerVertex = 3;

		const auto count = vertexCount * kFrameVectorsPerVertex;
		if (count == 0 || maxCacheBytes == 0) {
			recalculateFrame();
			return;
		}

		const auto stage = static_cast<char>(Stage::Frame);
		const KeyParts key{ {{
			{&stage, sizeof(stage)},
			{&vertexCount, sizeof(vertexCount)},
			{positions, vertexCount * sizeof(*positions)},
			{uvs, vertexCount * sizeof(*uvs)},
			{triangles, triangleCount * sizeof(*triangles)},
		}} };
		const auto hash = HashKey(key);

		const auto found = FindEntry(hash, key, count);
		if (found) {
			std::copy(found->result.begin(), found->result.end(), output);
			return;
		}

		if (recalculateFrame()) {
			StoreResult(hash, AssembleKey(key), output, count);
		}
	}

private:
	using MorphReference = std::weak_ptr<const void>;

	enum class Stage {
		Morph,
		Frame,
	};

	struct Entry {
		std::string keyBytes;
		std::vector<Morpher::Vector3> result;
		std::vector<MorphReference> morphReferences;
		std::size_t hash = 0;

		std::size_t Bytes() const {
			return sizeof(Entry) + keyBytes.capacity() + result.capacity() * sizeof(Morpher::Vector3) + morphReferences.capacity() * sizeof(MorphReference);
		}
	};

	struct ByteRange {
		const void* data = nullptr;
		std::size_t size = 0;
	};

	struct KeyParts {
		std::array<ByteRange, 5> fixed;
		const std::vector<MorphToApply>* morphs = nullptr;
	};

	// Emit the key in the same order for hashing, comparison, and storage.
	template<typename Visit>
	static bool VisitKeyParts(const KeyParts& key, Visit visit) {
		for (const auto& part : key.fixed) {
			if (part.size != 0 && !visit(part.data, part.size)) {
				return false;
			}
		}
		
		if (!key.morphs) {
			return true;
		}
		
		for (const auto& input : *key.morphs) {
			const auto* address = input.morph.get();
			if (!visit(&address, sizeof(address)) || !visit(&input.factor, sizeof(input.factor))) {
				return false;
			}
		}

		return true;
	}

	static std::size_t HashKey(const KeyParts& key) {
		XXH3_state_t state;
		XXH3_INITSTATE(&state);
		XXH3_64bits_reset(&state);
		VisitKeyParts(key, [&](const void* data, std::size_t size) {
			XXH3_64bits_update(&state, data, size);
			return true;
		});
		return static_cast<std::size_t>(XXH3_64bits_digest(&state));
	}

	static bool MatchesKey(const std::string& stored, const KeyParts& key) {
		std::size_t offset = 0;
		const bool matched = VisitKeyParts(key, [&](const void* data, std::size_t size) {
			if (size > stored.size() - offset || std::memcmp(stored.data() + offset, data, size) != 0) {
				return false;
			}
			offset += size;
			return true;
		});
		return matched && offset == stored.size();
	}

	static std::string AssembleKey(const KeyParts& key) {
		std::size_t size = 0;
		for (const auto& part : key.fixed) {
			size += part.size;
		}

		if (key.morphs) {
			constexpr auto bytesPerMorph = sizeof(const TriShapeVertexData*) + sizeof(float);
			size += key.morphs->size() * bytesPerMorph;
		}

		std::string bytes;
		bytes.reserve(size);

		VisitKeyParts(key, [&](const void* data, std::size_t length) {
			bytes.append(static_cast<const char*>(data), length);
			return true;
		});

		return bytes;
	}

	template<typename Pointer>
	static bool HasSameOwner(const MorphReference& reference, const Pointer& current) {
		// Address bytes are in the key. Ownership also has to match after a TRI reload.
		return !reference.owner_before(current) && !current.owner_before(reference);
	}

	static bool MatchesMorphReferences(const std::vector<MorphReference>& references, const std::vector<MorphToApply>& inputs) {
		if (references.size() != inputs.size()) {
			return false;
		}

		for (std::size_t refIndex = 0; refIndex < references.size(); ++refIndex) {
			if (!HasSameOwner(references[refIndex], inputs[refIndex].morph)) {
				return false;
			}
		}

		return true;
	}

	static std::vector<MorphReference> CollectMorphReferences(const std::vector<MorphToApply>& inputs) {
		std::vector<MorphReference> references;
		references.reserve(inputs.size());

		for (const auto& input : inputs) {
			references.emplace_back(input.morph);
		}

		return references;
	}

	std::shared_ptr<const Entry> FindEntry(std::size_t hash, const KeyParts& key, std::size_t count) {
		std::shared_ptr<const Entry> found;
		{
			std::lock_guard<std::mutex> lock(mutex);

			auto it = hashEntryMap.find(hash);
			if (it == hashEntryMap.end()) {
				return {};
			}

			found = *it->second;

			// Promote the hash match before validating the full key outside the lock.
			entries.splice(entries.begin(), entries, it->second);
		}

		if (!MatchesKey(found->keyBytes, key) || found->result.size() != count) {
			return {};
		}

		return found;
	}

	void StoreResult(std::size_t hash, std::string keyBytes, const Morpher::Vector3* computedResult, std::size_t resultCount, std::vector<MorphReference> morphReferences = {}) {
		auto newEntry = std::make_shared<Entry>();
		newEntry->keyBytes = std::move(keyBytes);
		newEntry->result.assign(computedResult, computedResult + resultCount);
		newEntry->morphReferences = std::move(morphReferences);
		newEntry->hash = hash;
		const auto newEntryBytes = newEntry->Bytes();

		std::lock_guard<std::mutex> lock(mutex);

		if (newEntryBytes > maxCacheBytes) {
			return;
		}

		auto it = hashEntryMap.find(hash);
		if (it != hashEntryMap.end()) {
			auto entryIterator = it->second;

			const auto& cachedEntry = *entryIterator;
			if (cachedEntry->keyBytes != newEntry->keyBytes) {
				return;
			}

			const auto& cachedReferences = cachedEntry->morphReferences;
			const auto& newReferences = newEntry->morphReferences;
			if (std::equal(cachedReferences.begin(), cachedReferences.end(), newReferences.begin(), newReferences.end(), HasSameOwner<MorphReference>)) {
				return;
			}

			storedBytes -= cachedEntry->Bytes();
			*entryIterator = newEntry;

			entries.splice(entries.begin(), entries, entryIterator);
		}
		else {
			// Allocate the list node before inserting into the hashEntryMap.
			decltype(entries) pendingEntries;
			pendingEntries.push_front(newEntry);
			hashEntryMap.emplace(hash, pendingEntries.begin());

			entries.splice(entries.begin(), pendingEntries);
		}

		storedBytes += newEntryBytes;

		// Recently used entries move to the front, so evict from the back.
		while (storedBytes > maxCacheBytes) {
			const auto& lruEntry = entries.back();
			storedBytes -= lruEntry->Bytes();
			hashEntryMap.erase(lruEntry->hash);

			entries.pop_back();
		}
	}

	std::list<std::shared_ptr<const Entry>> entries;
	std::unordered_map<std::size_t, decltype(entries)::iterator> hashEntryMap;
	std::size_t storedBytes = 0;
	std::size_t maxCacheBytes = 256ull * 1024 * 1024;
	std::mutex mutex;
};
