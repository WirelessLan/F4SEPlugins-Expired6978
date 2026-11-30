#pragma once

#include <algorithm>
#include <cstddef>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "shape.hpp"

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

	template<typename RecalculateFrameFn>
	void ApplyNormalsAndTangents(const Morpher::Vector3* positions, const Morpher::Vector3* uvs, std::size_t vertexCount, const Morpher::Triangle* triangles, std::size_t triangleCount, Morpher::Vector3* output, RecalculateFrameFn recalculateFrame) {
		constexpr std::size_t kFrameVectorsPerVertex = 3;

		const auto count = vertexCount * kFrameVectorsPerVertex;
		if (!count || maxCacheBytes == 0) {
			recalculateFrame();
			return;
		}

		auto key = BuildKey(positions, uvs, vertexCount, triangles, triangleCount);
		if (TryCopyResult(key, output, count)) {
			return;
		}

		if (recalculateFrame()) {
			StoreResult(std::move(key), output, count);
		}
	}

	template<typename ApplyMorphsFn>
	void ApplyMorphs(Morpher::Vector3* output, std::size_t count, const std::vector<MorphToApply>& inputs, ApplyMorphsFn applyMorphs) {
		if (!count || maxCacheBytes == 0) {
			applyMorphs();
			return;
		}

		auto key = BuildKey(output, count, inputs);
		if (TryCopyResult(key, output, count, inputs)) {
			return;
		}

		if (applyMorphs()) {
			StoreResult(std::move(key), output, count, CollectMorphReferences(inputs));
		}
	}

private:
	using MorphReference = std::weak_ptr<const void>;

	enum class Stage {
		Frame,
		Morph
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

	struct CacheKey {
		std::string bytes;
		std::size_t hash;

		explicit CacheKey(std::string bytes) : bytes(std::move(bytes)), hash(std::hash<std::string>{}(this->bytes)) {}
	};

	static void AppendKeyBytes(std::string& key, const void* data, std::size_t size) {
		if (size != 0) {
			key.append(static_cast<const char*>(data), size);
		}
	}

	static CacheKey BuildKey(const Morpher::Vector3* positions, const Morpher::Vector3* uvs, std::size_t vertexCount, const Morpher::Triangle* triangles, std::size_t triangleCount) {
		std::string key(1, static_cast<char>(Stage::Frame));
		AppendKeyBytes(key, &vertexCount, sizeof(vertexCount));
		AppendKeyBytes(key, positions, vertexCount * sizeof(*positions));
		AppendKeyBytes(key, uvs, vertexCount * sizeof(*uvs));
		AppendKeyBytes(key, triangles, triangleCount * sizeof(*triangles));
		return CacheKey(std::move(key));
	}

	static CacheKey BuildKey(const Morpher::Vector3* vertices, std::size_t count, const std::vector<MorphToApply>& inputs) {
		std::string key(1, static_cast<char>(Stage::Morph));
		AppendKeyBytes(key, &count, sizeof(count));
		AppendKeyBytes(key, vertices, count * sizeof(*vertices));

		for (const auto& input : inputs) {
			const auto* address = input.morph.get();
			AppendKeyBytes(key, &address, sizeof(address));
			AppendKeyBytes(key, &input.factor, sizeof(input.factor));
		}

		return CacheKey(std::move(key));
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

	std::shared_ptr<const Entry> FindEntry(const CacheKey& key, std::size_t count) {
		std::shared_ptr<const Entry> found;
		{
			std::lock_guard<std::mutex> lock(mutex);

			auto it = hashEntryMap.find(key.hash);
			if (it == hashEntryMap.end()) {
				return {};
			}

			found = *it->second;

			// Promote the hash match before validating the full key outside the lock.
			entries.splice(entries.begin(), entries, it->second);
		}

		if (found->keyBytes != key.bytes || found->result.size() != count) {
			return {};
		}

		return found;
	}

	bool TryCopyResult(const CacheKey& key, Morpher::Vector3* output, std::size_t count) {
		auto found = FindEntry(key, count);
		if (!found) {
			return false;
		}

		std::copy(found->result.begin(), found->result.end(), output);
		return true;
	}

	bool TryCopyResult(const CacheKey& key, Morpher::Vector3* output, std::size_t count, const std::vector<MorphToApply>& inputs) {
		auto found = FindEntry(key, count);
		if (!found || !MatchesMorphReferences(found->morphReferences, inputs)) {
			return false;
		}

		std::copy(found->result.begin(), found->result.end(), output);
		return true;
	}

	void StoreResult(CacheKey key, const Morpher::Vector3* computedResult, std::size_t resultCount, std::vector<MorphReference> morphReferences = {}) {
		auto newEntry = std::make_shared<Entry>();
		newEntry->keyBytes = std::move(key.bytes);
		newEntry->result.assign(computedResult, computedResult + resultCount);
		newEntry->morphReferences = std::move(morphReferences);
		newEntry->hash = key.hash;
		const auto newEntryBytes = newEntry->Bytes();

		std::lock_guard<std::mutex> lock(mutex);

		if (newEntryBytes > maxCacheBytes) {
			return;
		}

		auto it = hashEntryMap.find(key.hash);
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
			hashEntryMap.emplace(key.hash, pendingEntries.begin());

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
